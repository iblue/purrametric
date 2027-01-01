//! The support of a blend by a curve: at a cliff edge the ball rolls along an edge instead of a face. Its contact point
//! lies on the curve at the parameter s, and the direction from there to the centre of the ball is the normal of the
//! support, at the angle φ about the curve. (s, φ) stand where the parameters of a surface stand for a support by a
//! surface, so that the system of a cross section has the same form for both: S(s, φ) = C(s), with the unit normal
//! n(s, φ) = cos φ · N(s) + sin φ · B(s) of a frame along the curve. The surface of that form is degenerate (S_φ = 0),
//! but the centre S + r·n is the tube of radius r about the curve, which is regular.
//!
//! The curve is an edge of a face, so its contact points lie on the boundary of that face: a contact curve on this
//! support has its curve on the surface of the face like one on a support by a surface, by the curve of the edge on it.

use std::fmt;
use std::ops::Range;
use std::sync::Arc;

use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, Vec2, Vec3, atan2, classify, compare_parameters, equal_exact, same_parameter,
    sin_cos,
};

use crate::continued::{ContinuedPieces, Holder, PieceEnds};
use crate::curve::{Continuation, Curve};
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
/// Invariant: `reference` is a unit vector, not parallel to the tangent of `curve` over the range of the blend;
/// `pcurve` is `curve` on `surface`, in the parameter of `curve`; `reach` is the domain of `curve` with the pieces of
/// `beyond` (see [`CurveSupport::reach`]), which holds the range of the blend; `whole_turn` says whether the range of
/// the blend is a whole turn of a closed curve. `beyond` continues `curve` at each end of its data where they end with
/// [`crate::DomainLimit::EndOfData`], piece k from the end of piece k − 1 (of the data for k = 0) up to the length of
/// the range of the blend farther ([`Stride`]): part of the data of the support, not of its definition, so that == and
/// the hash do not depend on them. Established by [`CurveSupport::new`] and [`CurveSupport::continued`] from an edge of
/// a face.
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

/// What continues the curve of a support beyond the ends of its data: the pieces, and the number of the curve on the
/// surface of the support among the curves of each piece in the parameter planes.
///
/// Invariant: `lane` < 2. Established by [`CurveSupport::continued`].
struct Beyond {
    pieces: ContinuedPieces<Stride>,
    lane: usize,
}

/// The ends of the pieces of the continuation of the curve of a support: each the length of the range of the blend
/// farther than the one before ([`CurveSupport::continued`]).
///
/// Invariant: the stride is finite and longer than the parameter resolution at the ends of the range of the blend.
/// Established by [`CurveSupport::continued`]; beyond, [`Stride::stop_after`] checks it at each piece.
#[derive(Clone, Copy, Debug)]
struct Stride(f64);

impl PieceEnds for Stride {
    /// One stride beyond `from`, outwards.
    ///
    /// # Preconditions
    /// The stride reaches beyond `from` by more than the parameter resolution there, the rule of [`PieceEnds`]: a
    /// range of a blend that short beside a parameter that large gives the support no continuation.
    fn stop_after(&self, end: usize, from: f64) -> f64 {
        let (at, outwards) = if end == 0 {
            (from - self.0, Comparison::Less)
        } else {
            (from + self.0, Comparison::Greater)
        };
        assert!(
            compare_parameters(at, from) == outwards,
            "a piece of the continuation of a support ends one stride ({}) beyond its start {from}, by more than the \
             parameter resolution there",
            self.0
        );
        at
    }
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
/// surface (u = s, v = φ). The point does not depend on φ: its derivatives by φ vanish and are not held.
///
/// A record of values, with no invariant of its own as its fields are open: as [`CurveSupport::at`] makes it, the
/// values at one (s, φ), `normal` a unit vector; a value built otherwise is not one the build reads.
pub struct CurveSupportPoint {
    /// The point C(s) of the curve.
    pub point: Vec3,
    /// The unit normal n(s, φ) = cos φ · N(s) + sin φ · B(s).
    pub normal: Vec3,
    /// C′(s).
    pub su: Vec3,
    /// ∂n/∂s.
    pub nu: Vec3,
    /// ∂n/∂φ.
    pub nv: Vec3,
    /// C″(s).
    pub suu: Vec3,
    /// ∂²n/∂s².
    pub nuu: Vec3,
    /// ∂²n/∂s∂φ.
    pub nuv: Vec3,
    /// ∂²n/∂φ², which is −n.
    pub nvv: Vec3,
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
    /// support goes on along pieces of the continuation, each as long as `range` in the parameter of the curve, built
    /// as a search for a contact point reaches them ([`CurveSupport::window`]). The pieces follow from the definition
    /// alone, each from the end of the one before, so they do not depend on which searches asked first.
    ///
    /// # Preconditions
    /// As for [`CurveSupport::new`]; `continuation` continues `curve`, `lane` < 2, `range` is longer than the parameter
    /// resolution at its ends, and so is its length at each end of a piece of the continuation
    /// ([`PieceEnds::stop_after`]; checked there, as each piece is built).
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
        assert!(
            lane < 2,
            "a curve lies on two surfaces, the curve on the support is number 0 or 1, got {lane}"
        );
        let stride = range.end - range.start;
        assert!(
            stride.is_finite() && compare_parameters(range.end, range.start) == Comparison::Greater,
            "a support is continued along a range longer than the parameter resolution at its ends: each piece of the \
             continuation is that long, got {range:?}"
        );
        let mut support = CurveSupport::new(curve, surface, pcurve, range);
        support.beyond = Some(Arc::new(Beyond {
            pieces: ContinuedPieces::new(continuation, Stride(stride)),
            lane,
        }));
        support
    }

    /// The range of s in which a contact point is sought from s: the reach of the curve ([`Self::reach`]), and beyond
    /// an end of its data that ends with [`crate::DomainLimit::EndOfData`] the pieces of its continuation up to the
    /// first that reaches one stride beyond s, built as far as needed, or up to where the continuation ends. Depends on
    /// s and the definition alone, never on what was asked before.
    ///
    /// # Cost
    /// O(1) without a continuation or within the data; otherwise the pieces up to one stride beyond s, built once.
    pub fn window(&self, s: f64) -> pm_numerics::Range {
        let Some(beyond) = &self.beyond else {
            return self.reach;
        };
        let Stride(stride) = *beyond.pieces.ends();
        let reach_of = |end: usize, wanted: f64| beyond.pieces.walk(&self.curve, end, wanted, |_| ()).reached;
        pm_numerics::Range::new(reach_of(0, s - stride), reach_of(1, s + stride))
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
        match beyond.pieces.holder(&self.curve, s) {
            Holder::Data => (&self.curve, &self.pcurve),
            Holder::Piece(piece) => (&piece.curve, &piece.pcurves[beyond.lane]),
            Holder::Ends(why) => {
                panic!("the support by a curve holds s = {s} in a window, the curve ended with {why:?}")
            }
        }
    }

    /// The curve.
    pub fn curve(&self) -> &Curve {
        &self.curve
    }

    /// The range of s in which a contact point on the curve is sought: the domain of the curve over all parameters
    /// ([`CurveEval::domain`]), with an infinite end where the curve runs on without end. It ends where the curve
    /// ends: the bounds of a search for a contact point on it, which the curve can only be evaluated within.
    ///
    /// The Newton of a cross section moves s freely; bounded by the reach, it stops at the end of a curve that ends (a
    /// branch of an intersection), and a ball that would roll beyond it has no cross section there.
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

    /// The boundaries of the spans of the curve in [s0, s1], ascending, with s0 and s1: those of its data and of the
    /// pieces of its continuation, each over its part, the joints between them once.
    ///
    /// # Preconditions
    /// s0 ≤ s1, both in one window of the support ([`Self::window`]).
    ///
    /// # Cost
    /// The spans of the curve and of the pieces over [s0, s1], built once; an allocation.
    pub fn spans(&self, s0: f64, s1: f64) -> Vec<f64> {
        let Some(beyond) = &self.beyond else {
            return self.curve.spans(s0, s1);
        };
        let mut ends: Vec<f64> = Vec::new();
        for (lo, hi, curve) in beyond.pieces.parts(&self.curve, s0, s1) {
            let skip = usize::from(!ends.is_empty());
            ends.extend(curve.spans(lo, hi).into_iter().skip(skip));
        }
        ends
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

    /// The support at (s, φ): the point of the curve and the normal at the angle φ about it, with their derivatives.
    ///
    /// # Preconditions
    /// s lies where the support reaches ([`CurveSupport::new`]), and the tangent does not vanish there.
    ///
    /// # Cost
    /// The derivatives of the curve up to the third order; the pieces of a continuation up to s where it is continued.
    pub fn at(&self, s: f64, phi: f64) -> CurveSupportPoint {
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
        CurveSupportPoint {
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

    /// The support by the line along x on the plane z = 0 (lane 0 of a continuation onto it and the plane y = 0) over
    /// [0, 10], its data bounded with `limits`, continued as far as `reach`; with its continuation.
    fn continued_line(
        limits: [crate::DomainLimit; 2],
        reach: (f64, f64),
    ) -> (CurveSupport, Arc<crate::test_support::StraightContinuation>) {
        continued_line_over(limits, reach, 0.0..10.0)
    }

    /// [`continued_line`] for a blend over `range` within the data [0, 10].
    fn continued_line_over(
        limits: [crate::DomainLimit; 2],
        reach: (f64, f64),
        range: Range<f64>,
    ) -> (CurveSupport, Arc<crate::test_support::StraightContinuation>) {
        let floor = crate::test_support::plane(Vec3::ZERO, Vec3::Z);
        let wall = crate::test_support::plane(Vec3::ZERO, -Vec3::Y);
        let continuation = Arc::new(crate::test_support::StraightContinuation::new(
            Vec3::ZERO,
            Vec3::X,
            [&floor, &wall],
            (0.0, 10.0),
            reach,
        ));
        let curve = crate::test_support::straight_data(Vec3::ZERO, Vec3::X, (0.0, 10.0), limits);
        let on_floor = continuation.image(0, (0.0, 10.0)).bounded(limits);
        let support = CurveSupport::continued(
            Curve::Nurbs(Arc::new(curve)),
            floor,
            PCurve::Nurbs2(Arc::new(on_floor)),
            range,
            continuation.clone(),
            0,
        );
        (support, continuation)
    }

    #[test]
    #[should_panic(expected = "a support is continued along a range longer than the parameter resolution")]
    fn a_support_continued_along_a_range_within_the_parameter_resolution_is_a_violated_precondition() {
        // 5 · 10⁻¹³ at 1: below the resolution there, 2 · 10⁻¹².
        continued_line_over([crate::DomainLimit::EndOfData; 2], (-100.0, 100.0), 1.0..1.0 + 5e-13);
    }

    #[test]
    #[should_panic(expected = "by more than the parameter resolution there")]
    fn a_piece_one_stride_long_within_the_parameter_resolution_at_its_start_is_a_violated_precondition() {
        // The range 4 · 10⁻¹² at 0 is longer than the resolution there (10⁻¹²); the first piece beyond the data starts
        // at 10, where the resolution is 1.1 · 10⁻¹¹, and would end within it.
        let (support, _) = continued_line_over([crate::DomainLimit::EndOfData; 2], (-100.0, 100.0), 0.0..4e-12);
        support.point(10.5);
    }

    #[test]
    fn a_continued_support_goes_on_along_its_pieces_by_strides_from_the_end_of_its_data() {
        // The general case within the data, the special one beyond: the window about s reaches one stride (the length
        // of the range, 10) beyond s, along pieces each a stride long from the end of the data; a point and its place
        // on the surface beyond the data are those of the line.
        let (support, _) = continued_line([crate::DomainLimit::EndOfData; 2], (-100.0, 100.0));
        let window = support.window(5.0);
        assert_eq!((window.lo(), window.hi()), (-10.0, 20.0));
        let window = support.window(35.0);
        assert_eq!((window.lo(), window.hi()), (0.0, 50.0));
        for s in [-7.5, 3.0, 10.0, 23.5, 41.0] {
            assert!(support.point(s).dist(Vec3::new(s, 0.0, 0.0)) < 1e-12, "at {s}");
            let uv = support.on_surface(s);
            assert!(
                support.surface().eval(uv.x, uv.y).dist(Vec3::new(s, 0.0, 0.0)) < 1e-12,
                "on the floor at {s}"
            );
        }
        // Within the data the point is that of the curve.
        assert_eq!(support.point(3.0), support.curve().eval(3.0));
    }

    #[test]
    fn the_spans_of_a_support_by_a_curve_are_those_of_its_data_and_of_the_pieces_beyond_them() {
        // Without a continuation those of the curve; beyond the data [0, 10] each end of the data and of a piece, a
        // stride (10) long, is one boundary. The data and each piece have a knot of their own at their middle.
        assert_eq!(circle().spans(0.1, 4.0), circle().curve().spans(0.1, 4.0));
        let (line, _) = continued_line([crate::DomainLimit::EndOfData; 2], (-100.0, 100.0));
        assert_eq!(line.spans(2.0, 7.0), vec![2.0, 5.0, 7.0]);
        assert_eq!(line.spans(2.0, 14.0), vec![2.0, 5.0, 10.0, 14.0]);
        assert_eq!(line.spans(-4.0, 23.0), vec![-4.0, 0.0, 5.0, 10.0, 15.0, 20.0, 23.0]);
    }

    #[test]
    fn a_continued_support_gives_the_same_answers_whatever_was_asked_before() {
        // One support asked near the data first and then far beyond, the other far beyond at once: the same windows,
        // points and places, within the accuracy of a measurement.
        use crate::test_support::{same_value, same_vector, same_vector2};
        let (stepwise, _) = continued_line([crate::DomainLimit::EndOfData; 2], (-100.0, 100.0));
        let (at_once, _) = continued_line([crate::DomainLimit::EndOfData; 2], (-100.0, 100.0));
        stepwise.window(5.0);
        stepwise.point(12.0);
        stepwise.window(25.0);
        for s in [47.0, 12.0, -13.0] {
            let w = (at_once.window(s), stepwise.window(s));
            assert!(
                same_value(w.0.lo(), w.1.lo()) && same_value(w.0.hi(), w.1.hi()),
                "the window about {s}: {:?} against {:?}",
                (w.0.lo(), w.0.hi()),
                (w.1.lo(), w.1.hi())
            );
            assert!(same_vector(at_once.point(s), stepwise.point(s)), "at {s}");
            assert!(same_vector2(at_once.on_surface(s), stepwise.on_surface(s)), "at {s}");
            assert!(
                same_vector(at_once.at(s, 0.3).normal, stepwise.at(s, 0.3).normal),
                "at {s}"
            );
        }
    }

    #[test]
    fn a_support_is_continued_only_beyond_an_end_of_data_and_as_far_as_its_continuation_reaches() {
        // Data that end at a pole before 0: nothing continues them there, and no piece is asked; beyond 10 the
        // continuation ends at 25, and the window with it.
        let (support, continuation) = continued_line(
            [crate::DomainLimit::Pole, crate::DomainLimit::EndOfData],
            (-100.0, 25.0),
        );
        let window = support.window(20.0);
        assert_eq!((window.lo(), window.hi()), (0.0, 20.0));
        assert_eq!(continuation.asked(0), 0);
        let window = support.window(-50.0);
        assert_eq!(window.lo(), 0.0);
        assert_eq!(continuation.asked(0), 0);
    }

    #[test]
    #[should_panic(expected = "the curve ended with Singular")]
    fn a_continued_support_read_beyond_where_its_continuation_ends_is_a_violated_precondition() {
        let (support, _) = continued_line([crate::DomainLimit::EndOfData; 2], (-100.0, 25.0));
        support.point(31.0);
    }

    #[test]
    #[should_panic(expected = "the curve on the support is number 0 or 1")]
    fn a_support_on_a_third_lane_is_a_violated_precondition() {
        let floor = crate::test_support::plane(Vec3::ZERO, Vec3::Z);
        let continuation = Arc::new(crate::test_support::StraightContinuation::new(
            Vec3::ZERO,
            Vec3::X,
            [&floor, &floor],
            (0.0, 10.0),
            (-100.0, 100.0),
        ));
        let curve =
            crate::test_support::straight_data(Vec3::ZERO, Vec3::X, (0.0, 10.0), [crate::DomainLimit::EndOfData; 2]);
        CurveSupport::continued(
            Curve::Nurbs(Arc::new(curve)),
            floor,
            PCurve::Nurbs2(Arc::new(continuation.image(0, (0.0, 10.0)))),
            0.0..10.0,
            continuation,
            2,
        );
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
