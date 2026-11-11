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
use std::fmt;
use std::ops::Range;
use std::sync::Arc;

use pm_cache::ChainCache;
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, Placement, Vec2, Vec3, atan2, classify, compare_exact, equal_exact, same_parameter,
    sin_cos,
};

use crate::curve::{Continuation, Curve, CurveContinuation};
use crate::domain::DomainLimit;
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
/// is `curve` on `surface`, in the parameter of `curve`; `reach` is the domain of `curve` with the pieces of `beyond`
/// (see [`CurveSupport::reach`]), which holds the range of the blend; `whole_turn` says whether the range of the blend
/// is a whole turn of a closed curve. `beyond` continues `curve` at each end of its data, piece k from the end of piece
/// k − 1 (of the data for k = 0) up to `stride` farther ([`CurveSupport::extended`]): part of the data of the support,
/// not of its definition, so that == and the hash do not depend on them. Established by [`CurveSupport::new`] and
/// [`CurveSupport::continued`] from an edge of a face, and kept by [`CurveSupport::extended`].
#[derive(Clone)]
pub struct CurveSupport {
    curve: Curve,
    surface: Surface,
    pcurve: PCurve,
    reference: Vec3,
    reach: pm_numerics::Range,
    whole_turn: bool,
    beyond: Option<Arc<Beyond>>,
}

/// What continues the curve of a support beyond the ends of its data, with the pieces built so far.
///
/// Invariant: piece k at an end reaches from the end of piece k − 1 (of the data of the curve for k = 0) `stride`
/// farther, and carries the curve on the surface of the support as its curve number `lane`; an error ends the chain
/// with the reason why the curve does not reach that far. So every piece follows from the definition alone, whoever
/// asked how far before. Established by [`CurveSupport::piece`], which builds the pieces in order.
struct Beyond {
    continuation: Arc<dyn Continuation>,
    lane: usize,
    stride: f64,
    pieces: [ChainCache<Result<Arc<CurveContinuation>, DomainLimit>>; 2],
}

impl fmt::Debug for CurveSupport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("CurveSupport")
            .field("curve", &self.curve)
            .field("surface", &self.surface)
            .field("reach", &self.reach)
            .finish_non_exhaustive()
    }
}

/// The same support: the same definition, whatever pieces of its continuation it holds.
impl PartialEq for CurveSupport {
    fn eq(&self, o: &CurveSupport) -> bool {
        self.curve == o.curve
            && self.surface == o.surface
            && self.pcurve == o.pcurve
            && equal_exact(
                &self.reference,
                &o.reference,
                "the reference of the frames of a definition, a value it was made with, not a measurement",
            )
            && self.whole_turn == o.whole_turn
    }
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
    /// The reach of the curve ([`Self::reach`]) is taken here, once per support: its domain over all parameters.
    ///
    /// # Preconditions
    /// The tangent of `curve` does not vanish on `range`; `range` lies in the domain of `curve`; `curve` is no surface
    /// curve, whose domain needs a finite window. A curve that ends (a bounded NURBS, the branch of an intersection)
    /// reaches as far beyond `range` as a ball of the blend can touch it: its creator continues it before.
    ///
    /// # Cost
    /// The domain of `curve`, O(1).
    pub fn new(curve: Curve, surface: Surface, pcurve: PCurve, range: Range<f64>) -> CurveSupport {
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
        let reach = curve
            .domain(f64::NEG_INFINITY, f64::INFINITY)
            .range
            .expect("the curve is defined over the range of the blend, the precondition");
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
            beyond: None,
        }
    }

    /// [`CurveSupport::new`] for an edge whose curve `continuation` continues beyond the ends of its data (the data of
    /// an intersection), with `pcurve` its curve number `lane` on the surfaces of the continuation: beyond its data the
    /// support goes on along pieces of the continuation, each as long as `range` in the parameter of the curve, built as
    /// a search for a contact point reaches them ([`CurveSupport::window`]).
    ///
    /// Decision: the pieces follow from the definition alone (each from the end of the one before, the length of the
    /// range farther) and are built where a search asks, not over a reach guessed beforehand. The contact point of a
    /// ball that rolls along a cliff edge can travel farther along it than the blend reaches beyond its chain (136 mm
    /// along the cliff for a piece of a round along a circle of radius 34). Rejected: a support extended over a fixed
    /// reach before the blend is built.
    ///
    /// # Preconditions
    /// As for [`CurveSupport::new`]; `continuation` continues `curve`, `lane` < 2, `range` is not empty.
    ///
    /// # Cost
    /// As for [`CurveSupport::new`]; the pieces of the continuation as they are reached.
    pub fn continued(
        curve: Curve,
        surface: Surface,
        pcurve: PCurve,
        range: Range<f64>,
        continuation: Arc<dyn Continuation>,
        lane: usize,
    ) -> CurveSupport {
        let stride = range.end - range.start;
        let mut support = CurveSupport::new(curve, surface, pcurve, range);
        support.beyond = Some(Arc::new(Beyond {
            continuation,
            lane,
            stride,
            pieces: [ChainCache::new(), ChainCache::new()],
        }));
        support
    }

    /// Piece k of the continuation at `end` (0 before, 1 beyond), built with those before it if they are not yet.
    fn piece<'b>(
        &self,
        beyond: &'b Beyond,
        end: usize,
        k: usize,
    ) -> Option<&'b Result<Arc<CurveContinuation>, DomainLimit>> {
        let data = self.reach;
        beyond.pieces[end].get(k, |previous| {
            let (from, at) = match previous {
                None => (None, if end == 0 { data.lo() } else { data.hi() }),
                Some(Ok(piece)) => {
                    let r = piece
                        .curve
                        .domain(f64::NEG_INFINITY, f64::INFINITY)
                        .range
                        .expect("a piece has a domain");
                    (Some(piece.as_ref()), if end == 0 { r.lo() } else { r.hi() })
                }
                Some(Err(_)) => return None,
            };
            let target = if end == 0 {
                at - beyond.stride
            } else {
                at + beyond.stride
            };
            Some(beyond.continuation.beyond(from, end, target).map(Arc::new))
        })
    }

    /// The range of s in which a contact point is sought from s: the reach of the curve ([`Self::reach`]), and beyond
    /// an end of its data the pieces of its continuation up to one stride beyond s, built as far as needed, or up to
    /// where the continuation ends. Depends on s and the definition alone, never on what was asked before.
    ///
    /// # Cost
    /// O(1) without a continuation or within the data; otherwise the pieces up to one stride beyond s, built once.
    pub fn window(&self, s: f64) -> pm_numerics::Range {
        let Some(beyond) = &self.beyond else {
            return self.reach;
        };
        let reach_of = |end: usize| -> f64 {
            let wanted = if end == 0 { s - beyond.stride } else { s + beyond.stride };
            let mut at = if end == 0 { self.reach.lo() } else { self.reach.hi() };
            let outwards = if end == 0 { Ordering::Less } else { Ordering::Greater };
            let short = |at: f64| {
                compare_exact(
                    wanted,
                    at,
                    "the end of a window against the end of the pieces, both of the parameter of one curve",
                ) == outwards
            };
            let mut k = 0;
            while short(at) {
                match self.piece(beyond, end, k) {
                    Some(Ok(piece)) => {
                        let r = piece
                            .curve
                            .domain(f64::NEG_INFINITY, f64::INFINITY)
                            .range
                            .expect("a piece has a domain");
                        at = if end == 0 { r.lo() } else { r.hi() };
                        k += 1;
                    }
                    Some(Err(_)) | None => break,
                }
            }
            at
        };
        pm_numerics::Range::new(reach_of(0), reach_of(1))
    }

    /// The curve and its curve on the surface that hold s: the data of the curve, or the piece of the continuation
    /// that holds s beyond them.
    ///
    /// # Preconditions
    /// s lies in a window of the support ([`Self::window`]).
    fn holding(&self, s: f64) -> (&Curve, &PCurve) {
        let Some(beyond) = &self.beyond else {
            return (&self.curve, &self.pcurve);
        };
        let end = match self.reach.holds(s) {
            Placement::Before => 0,
            Placement::Beyond => 1,
            Placement::Within => return (&self.curve, &self.pcurve),
        };
        for k in 0.. {
            match self.piece(beyond, end, k) {
                Some(Ok(piece)) => {
                    let r = piece.curve.domain(f64::NEG_INFINITY, f64::INFINITY).range;
                    if r.is_some_and(|r| r.holds(s) == Placement::Within) {
                        return (&piece.curve, &piece.pcurves[beyond.lane]);
                    }
                }
                Some(Err(_)) | None => break,
            }
        }
        (&self.curve, &self.pcurve)
    }

    /// The curve.
    pub fn curve(&self) -> &Curve {
        &self.curve
    }

    /// The range of s in which a contact point on the curve is sought: the domain of the curve over all parameters
    /// ([`CurveEval::domain`]), with an infinite end where the curve runs on without end. It ends where the curve
    /// ends: the bounds of a search for a contact point on it, which the curve can only be evaluated within.
    ///
    /// Why bounded: the Newton of a cross section moves s freely, and on a curve that ends (a branch of an intersection)
    /// it left the curve far behind its end: the round of bug report 2026-11-01-233018 (and four more of that night)
    /// asked for s = −8423, far beyond the end of the branch, and the evaluation aborted. Bounded by the reach, Newton
    /// stops at the end, and a ball that would roll beyond it has no cross section there.
    ///
    /// Decision: the domain over all parameters, which every curve gives at no cost: in closed form, and on a NURBS
    /// curve from its knots and the behaviour at its ends. The branch of an intersection is data up to where its
    /// creator traced it, and the creator of the blend continues an edge on such a curve over the region the ball can
    /// reach before it builds the support, so that its domain is the window of the blend. Rejected (until the branches
    /// of intersections were data): a window per support in arc length beyond the range of the blend, which bounded the
    /// tracing of a branch that never ends; the window for every curve, which bounded the Newton of a cross section on
    /// a line or a circle where the curve goes on (24 part tests, up to 150 times as many failed Newtons).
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

    /// The point of the curve at s: on its data, or on the piece of its continuation that holds s.
    ///
    /// # Preconditions
    /// s lies in a window of the support ([`Self::window`]).
    pub fn point(&self, s: f64) -> Vec3 {
        self.holding(s).0.eval(s)
    }

    /// (u, v) on [`Self::surface`] of the point of the curve at s.
    pub fn on_surface(&self, s: f64) -> Vec2 {
        self.holding(s).1.eval(s)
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
        let d = self.holding(s).0.derivatives(s, 3);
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
    use crate::{Circle, Frame, Line2, Plane, SurfaceEval};

    /// A circle of radius 2 about z on the plane z = 0, the curve of the frame.
    fn circle() -> CurveSupport {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let curve = Curve::Circle(Circle::new(frame, 2.0));
        let plane = Surface::Plane(Plane::new(frame));
        let pcurve = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        CurveSupport::new(curve, plane, pcurve, 0.0..1.0)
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

    #[test]
    fn the_reach_of_a_curve_that_ends_is_its_domain() {
        // A straight quintic along x over [−3, 5] on the plane z = 0, bounded where its data end, as the branch of an
        // intersection is: the reach is the range of its data, whatever the range of the blend.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let points: [Vec3; 6] = std::array::from_fn(|k| Vec3::new(-3.0 + 8.0 * k as f64 / 5.0, 0.0, 0.0));
        let line = crate::NurbsCurve::from_c2_quintics(&[-3.0, 5.0], &[points], None)
            .expect("regular")
            .bounded([crate::DomainLimit::EndOfData; 2]);
        let on_plane = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        let support = CurveSupport::new(
            Curve::Nurbs(std::sync::Arc::new(line)),
            Surface::Plane(Plane::new(frame)),
            on_plane,
            0.0..1.0,
        );
        assert_eq!((support.reach().lo(), support.reach().hi()), (-3.0, 5.0));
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
