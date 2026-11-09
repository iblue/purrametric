//! The support of a blend by a curve: at a cliff edge the ball rolls along an edge instead of a face. Its contact point
//! lies on the curve at the parameter s, and the direction from there to the centre of the ball is the normal of the
//! support, at the angle φ about the curve. (s, φ) stand where the parameters of a surface stand for a support by a
//! surface, so that the system of a cross section has the same form for both: S(s, φ) = C(s), with the unit normal
//! n(s, φ) = cos φ · N(s) + sin φ · B(s) of a frame along the curve. The surface of that form is degenerate (S_φ = 0),
//! but the centre S + r·n is the tube of radius r about the curve, which is regular.
//!
//! The curve is an edge of a face, so its contact points lie on the boundary of that face: a contact curve on this
//! support has its curve on the surface of the face like one on a support by a surface, by the curve of the edge on it.

use std::cmp::Ordering;
use std::ops::Range;

use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, Vec2, Vec3, atan2, classify, compare_exact, same_parameter, sin_cos,
};

use crate::curve::Curve;
use crate::eval::{CurveEval, PCurveEval};
use crate::pcurve::PCurve;
use crate::surface::Surface;

/// The value of a unit vector field and its first two derivatives.
#[derive(Clone, Copy)]
struct Moving {
    value: Vec3,
    first: Vec3,
    second: Vec3,
}

impl Moving {
    /// The unit vector along a(s) from a, a′ and a″: u = a / |a|, u′ = (a′ − u·p) / |a| with p = u · a′, and
    /// u″ = (a″ − 2·u′·p − u·p′) / |a| with p′ = u′ · a′ + u · a″.
    ///
    /// # Preconditions
    /// `a` is not zero.
    fn unit(a: Vec3, a1: Vec3, a2: Vec3) -> Moving {
        let length = a.length();
        let value = a * (1.0 / length);
        let p = value.dot(a1);
        let first = (a1 - value * p) * (1.0 / length);
        let p1 = first.dot(a1) + value.dot(a2);
        let second = (a2 - first * (2.0 * p) - value * p1) * (1.0 / length);
        Moving { value, first, second }
    }
}

/// The curve a blend rolls on, with the frame the angle φ is measured in.
///
/// Invariant: `reference` is a unit vector, not parallel to the tangent of `curve` over the range of the blend; `pcurve`
/// is `curve` on `surface`, in the parameter of `curve`; `reach` is the domain of `curve` over the window of the blend
/// (see [`CurveSupport::reach`]), which holds the range of the blend; `whole_turn` says whether the range of the blend
/// is a whole turn of a closed curve. Established by [`CurveSupport::new`] from an edge of a face.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveSupport {
    curve: Curve,
    surface: Surface,
    pcurve: PCurve,
    reference: Vec3,
    reach: pm_numerics::Range,
    whole_turn: bool,
}

/// A support by a curve at (s, φ): the point and the unit normal with their derivatives, in the form of a support by a
/// surface. The point does not depend on φ.
pub(crate) struct CurvePoint {
    pub(crate) point: Vec3,
    pub(crate) normal: Vec3,
    pub(crate) su: Vec3,
    pub(crate) nu: Vec3,
    pub(crate) nv: Vec3,
    pub(crate) suu: Vec3,
    pub(crate) nuu: Vec3,
    pub(crate) nuv: Vec3,
    pub(crate) nvv: Vec3,
}

impl CurveSupport {
    /// The support by `curve`, a piece of an edge of a face on `surface` with the curve `pcurve` on it, for a blend over
    /// the parameters `range` of `curve`. The frame refers to the axis of a planar curve, which the tangent stands
    /// across everywhere. Circles and ellipses use their plane's normal, independent of the parameter seam. Endpoint
    /// tangents of a whole turn are parallel and cannot determine that plane: an arbitrary perpendicular there can
    /// become tangent a quarter turn later and make the moving frame singular. Other curves use the normal through
    /// their endpoint tangents, or a perpendicular when those are parallel.
    ///
    /// The reach of the curve ([`Self::reach`]) is taken here, once per support: on an open intersection curve over the
    /// window of `range` widened by the arc length `beyond()` at each end, on every other curve over all parameters.
    ///
    /// # Parameters
    /// - `beyond`: how far along the curve beyond each end of `range` the ball of the blend may touch it, an arc
    ///   length: its creator bounds the region the ball can reach. Asked only for an open intersection curve.
    ///
    /// # Preconditions
    /// The tangent of `curve` does not vanish on `range`; `range` lies in the domain of `curve`; `curve` is no surface
    /// curve, whose domain needs a finite window; `beyond()` is positive and finite.
    ///
    /// # Cost
    /// The domain of `curve`: for an open intersection curve `beyond()` and the tracing of its branch over the window
    /// on first use; O(1) for every other curve.
    pub fn new(
        curve: Curve,
        surface: Surface,
        pcurve: PCurve,
        range: Range<f64>,
        beyond: impl FnOnce() -> f64,
    ) -> CurveSupport {
        let tangent = |s: f64| {
            curve
                .derivative(s)
                .normalized()
                .expect("the tangent of a curve a blend rolls on does not vanish, the precondition")
        };
        let reference = match &curve {
            Curve::Circle(circle) => circle.frame().z(),
            Curve::Ellipse(ellipse) => ellipse.frame().z(),
            _ => {
                let (start, end) = (tangent(range.start), tangent(range.end));
                let across = start.cross(end);
                match classify(across.length(), ANGULAR_RESOLUTION) {
                    Comparison::Greater => across,
                    Comparison::Less | Comparison::Within => start.any_perpendicular(),
                }
            }
        };
        let (lo, hi) = match &curve {
            Curve::Intersection(_) if curve.period().is_none() => {
                let beyond = beyond();
                assert!(
                    beyond.is_finite()
                        && compare_exact(
                            beyond,
                            0.0,
                            "a length given by the creator against none, a precondition"
                        ) == Ordering::Greater,
                    "the reach beyond the range of a blend on a curve is a positive length, got {beyond}"
                );
                (
                    range.start - curve.parameter_reach(range.start, beyond),
                    range.end + curve.parameter_reach(range.end, beyond),
                )
            }
            _ => (f64::NEG_INFINITY, f64::INFINITY),
        };
        let reach = curve
            .domain(lo, hi)
            .range
            .expect("the curve is defined over the range of the blend, the precondition, which the window holds");
        let whole_turn = same_parameter(range.end - range.start, std::f64::consts::TAU);
        CurveSupport {
            whole_turn,
            reference: reference
                .normalized()
                .expect("a cross product beyond the resolution, or a perpendicular"),
            reach,
            curve,
            surface,
            pcurve,
        }
    }

    /// The curve.
    pub fn curve(&self) -> &Curve {
        &self.curve
    }

    /// The range of s in which a contact point on the curve is sought: the domain of the curve
    /// ([`CurveEval::domain`]), on an open intersection curve over the window of the blend, the range given to
    /// [`Self::new`] widened at each end by the parameter that covers the arc length given there
    /// ([`CurveEval::parameter_reach`]), on every other curve over all parameters, with an infinite end where the curve
    /// runs on without end. It ends where the curve ends, and on an open intersection curve at the window where it goes
    /// on beyond: the bounds of a search for a contact point on it, which the curve can only be evaluated within.
    ///
    /// Why bounded: the Newton of a cross section moves s freely, and on a curve that ends (a branch of an intersection
    /// curve) it left the curve far behind its end: the round of bug report 2026-11-01-233018 (and four more of that
    /// night) asked for s = −8423, far beyond the end of the branch, and the evaluation aborted. Bounded by the reach,
    /// Newton stops at the end, and a ball that would roll beyond it has no cross section there.
    ///
    /// Decision: on an open intersection curve the domain over the window, not over all parameters. That domain traces
    /// the branch to its ends, and a branch need not end near the body: a plane across the extension of a guided loft
    /// of half circles (whose u runs on around the whole circle without the surface having a period) cuts it in a loop
    /// that the branch runs around without ever coming back to its seed in the parameters, and the fillet of r = 14 on
    /// the edge of that plane traced it for more than 15 minutes until the memory ran out. The window ends are true
    /// bounds there: the creator gives as the length beyond the range how far the ball of the blend can reach along the
    /// curve, so a contact point beyond the window is none of this blend, and evaluating the curve there would trace
    /// it on towards an end that may lie before.
    ///
    /// Decision: every other curve keeps the domain over all parameters, which its definition gives at no cost: in
    /// closed form, and on a closed intersection curve, which has no end, everything. The window for every curve
    /// bounded the Newton of a cross section on a line or a circle where the curve goes on: steps cut at the window did
    /// not converge where they did before, in 24 part tests (up to 150 times as many failed Newtons); and on a closed
    /// intersection curve, whose window is at most half a period wide on each side ([`CurveEval::parameter_reach`]),
    /// the round of the pegs on a prism whose walls a cylinder leaves shorter than their rounds failed. A curve whose
    /// domain costs nothing needs no window.
    ///
    /// The rejected alternatives, judged again against the window: the reach over a window about the start of each
    /// search, as for a support by a surface, whose ends bind only within the window, so that Newton could still run
    /// past an end beyond it, and which costs a domain query per search; the window without the domain in it, which
    /// would let Newton leave a curve that ends within the window; the range of the edge, beyond which the ball goes
    /// on along the continuation of the curve. The objection to the window as the bound before, that a curve has no
    /// length of its own for it, falls with a window measured in arc length from the region of the ball.
    ///
    /// # Cost
    /// O(1), taken by [`Self::new`].
    pub fn reach(&self) -> pm_numerics::Range {
        self.reach
    }

    /// Whether the range of the blend given to [`Self::new`] is a whole turn of the curve, in the parameter of a circle
    /// or an ellipse: the rim of a bore, and no arc that ends along the blend.
    ///
    /// # Cost
    /// O(1), taken by [`Self::new`].
    pub fn is_whole_turn(&self) -> bool {
        self.whole_turn
    }

    /// The surface of the face whose edge the curve is.
    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// (u, v) on [`Self::surface`] of the point of the curve at s.
    pub fn on_surface(&self, s: f64) -> Vec2 {
        self.pcurve.eval(s)
    }

    /// (s, φ) of the contact point at s of a ball with the centre `centre`.
    ///
    /// # Preconditions
    /// `centre` does not lie on the tangent line at s.
    pub fn place(&self, s: f64, centre: Vec3) -> Vec2 {
        let frame = self.at(s, 0.0);
        let towards = centre - frame.point;
        Vec2::new(s, atan2(towards.dot(frame.nv), towards.dot(frame.normal)))
    }

    /// The support at (s, φ).
    ///
    /// # Cost
    /// The derivatives of the curve up to the third order.
    pub(crate) fn at(&self, s: f64, phi: f64) -> CurvePoint {
        let d = self.curve.derivatives(s, 3);
        let (c1, c2, c3) = (d.at(1), d.at(2), d.at(3));
        let t = Moving::unit(c1, c2, c3);
        let r = self.reference;
        let (q, q1, q2) = (t.value.dot(r), t.first.dot(r), t.second.dot(r));
        let n = Moving::unit(
            r - t.value * q,
            (t.first * q + t.value * q1) * -1.0,
            (t.second * q + t.first * (2.0 * q1) + t.value * q2) * -1.0,
        );
        let b = t.value.cross(n.value);
        let b1 = t.first.cross(n.value) + t.value.cross(n.first);
        let b2 = t.second.cross(n.value) + t.first.cross(n.first) * 2.0 + t.value.cross(n.second);
        let (sin, cos) = sin_cos(phi);
        let normal = n.value * cos + b * sin;
        CurvePoint {
            point: d.at(0),
            normal,
            su: c1,
            nu: n.first * cos + b1 * sin,
            nv: b * cos - n.value * sin,
            suu: c2,
            nuu: n.second * cos + b2 * sin,
            nuv: b1 * cos - n.first * sin,
            nvv: normal * -1.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;
    use crate::test_support::winding_ellipse;
    use crate::{Circle, Frame, Line2, Plane, SurfaceEval};

    /// A circle of radius 2 about z on the plane z = 0, the curve of the frame.
    fn circle() -> CurveSupport {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let curve = Curve::Circle(Circle::new(frame, 2.0));
        let plane = Surface::Plane(Plane::new(frame));
        let pcurve = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        CurveSupport::new(curve, plane, pcurve, 0.0..1.0, || {
            unreachable!("a circle has no window")
        })
    }

    /// The change of `f` from φ or s by central differences of the step `h`.
    fn slope(f: impl Fn(f64) -> Vec3, x: f64, h: f64) -> Vec3 {
        (f(x + h) - f(x - h)) * (1.0 / (2.0 * h))
    }

    #[test]
    fn the_reach_of_a_curve_without_end_is_unbounded() {
        // A circle is defined for every s; a curve that ends is bounded where it ends (the ball on the meridian of a
        // sphere in the tests of the blend surface).
        let reach = circle().reach();
        assert_eq!((reach.lo(), reach.hi()), (f64::NEG_INFINITY, f64::INFINITY));
    }

    /// The support by the branch of [`winding_ellipse`] over [0, 1], `beyond` the window.
    fn on_the_winding_ellipse(beyond: f64) -> CurveSupport {
        let ellipse = std::sync::Arc::new(winding_ellipse());
        let pcurve = PCurve::Intersection(ellipse.pcurve(crate::intersection_curve::Side::B));
        let plane = ellipse.b().clone();
        CurveSupport::new(Curve::Intersection(ellipse), plane, pcurve, 0.0..1.0, || beyond)
    }

    #[test]
    fn the_reach_of_an_intersection_curve_is_its_domain_over_the_window() {
        // The branch never ends, so the domain over all parameters would trace it for ever (until the bound on its
        // chunks); over the window it is the window: the parameter of an intersection curve is its arc length, within
        // the rounding of the steps.
        let reach = on_the_winding_ellipse(30.0).reach();
        assert!(
            (reach.lo() + 30.0).abs() < 1e-3 && (reach.hi() - 31.0).abs() < 1e-3,
            "{reach:?}"
        );
    }

    #[test]
    #[should_panic(expected = "positive length")]
    fn a_reach_beyond_the_range_of_no_length_is_a_bug() {
        on_the_winding_ellipse(0.0);
    }

    #[test]
    fn the_normal_is_a_unit_vector_across_the_curve() {
        let support = circle();
        for (s, phi) in [(0.0, 0.0), (0.7, 1.0), (2.5, -2.0), (5.5, 3.0)] {
            let p = support.at(s, phi);
            assert!((p.normal.length() - 1.0).abs() < 1e-14);
            assert!(p.normal.dot(p.su).abs() < 1e-13);
        }
    }

    #[test]
    fn closed_planar_supports_have_regular_frames_for_every_seam() {
        let frame = Frame::new(Vec3::ZERO, Vec3::new(1.0, 2.0, 3.0), Vec3::X).expect("nonparallel axes");
        for curve in [
            Curve::Circle(Circle::new(frame, 2.0)),
            Curve::Ellipse(crate::Ellipse::new(frame, 3.0, 2.0)),
        ] {
            for seam in [0.0, 0.37, 1.33] {
                let support = CurveSupport::new(
                    curve.clone(),
                    Surface::Plane(Plane::new(frame)),
                    PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
                    seam..seam + 2.0 * PI,
                    || unreachable!("a closed curve has no window"),
                );
                for step in 0..=16 {
                    let s = seam + (step as f64 / 16.0) * 2.0 * PI;
                    let at = support.at(s, 0.7);
                    assert!((at.normal.length() - 1.0).abs() < 1e-12, "seam {seam}, s {s}");
                    assert!(at.normal.dot(at.su).abs() < 1e-12);
                    assert!(at.nu.length().is_finite() && at.nuu.length().is_finite());
                }
            }
        }
    }

    #[test]
    fn the_derivatives_of_the_normal_are_those_of_its_values() {
        let support = circle();
        let (s, phi, h) = (0.7, 1.1, 1e-5);
        let p = support.at(s, phi);
        let close = |a: Vec3, b: Vec3, tol: f64| assert!((a - b).length() < tol, "{a:?} against {b:?}");
        close(p.nu, slope(|x| support.at(x, phi).normal, s, h), 1e-9);
        close(p.nv, slope(|x| support.at(s, x).normal, phi, h), 1e-9);
        close(p.nuu, slope(|x| support.at(x, phi).nu, s, h), 1e-9);
        close(p.nuv, slope(|x| support.at(x, phi).nv, s, h), 1e-9);
        close(p.nvv, slope(|x| support.at(s, x).nv, phi, h), 1e-9);
        close(p.suu, slope(|x| support.at(x, phi).su, s, h), 1e-9);
    }

    #[test]
    fn the_place_of_a_centre_is_the_angle_its_normal_points_at_it() {
        let support = circle();
        for phi in [0.0, FRAC_PI_2, 2.0, -1.0, PI - 0.1] {
            let p = support.at(0.4, phi);
            let centre = p.point + p.normal * 3.0;
            let place = support.place(0.4, centre);
            let again = support.at(0.4, place.y);
            assert!((again.normal - p.normal).length() < 1e-12, "at {phi}");
        }
    }

    #[test]
    fn the_curve_lies_on_the_surface_of_its_face_by_its_pcurve() {
        let support = circle();
        assert_eq!(support.on_surface(1.5), Vec2::new(1.5, 0.0));
        assert_eq!(support.surface().eval(1.5, 0.0), Vec3::new(1.5, 0.0, 0.0));
    }
}
