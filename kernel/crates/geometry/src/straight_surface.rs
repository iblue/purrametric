//! The straight continuation of a surface beside a box of its parameters: inside the box the base surface, beyond it
//! every parameter line goes on along its tangent at the rim of the box, at its speed there.
//!
//! **Definition.** With c the place of the box nearest to (u, v), each coordinate clamped to the range of the box, and
//! (a, b) = (u, v) − c: S(u, v) = B(c) + a · B_u(c) + b · B_v(c) + a · b · B_uv(c). Inside the box a = b = 0 and S is
//! the base B. Beyond one side one of a and b is not 0, and S is affine along the parameter lines across that side.
//! Beyond a corner both are, and the twist term a · b · B_uv(c) keeps S_u and S_v continuous across the lines between
//! the corner region and the side regions. So S has the parameters of the base, is C1 across the rim of the box, and
//! its second derivatives may jump there: the rim is a joint of [`C1_JOINT_ORDER`]. In a direction in which the base is
//! periodic the surface has no ends: that coordinate is never clamped, and the base runs on as itself.
//!
//! **One order more.** Beyond the box a derivative of S of the order n is a derivative of the base of the order n + 1
//! at the rim. Beyond the box in u (v inside) ∂uⁱ ∂vʲ S is ∂vʲ B(c) + a · ∂u ∂vʲ B(c) for i = 0, ∂u ∂vʲ B(c) for i = 1
//! and 0 for i ≥ 2; beyond in v alike; beyond a corner only the orders (0, 0), (1, 0), (0, 1) and (1, 1) are not 0. The
//! third derivatives so take the fourth ones of the base ([`SurfaceEval::fourth_derivatives`]), which every base has
//! ([`StraightSurface::beside`]); the surface has no fourth derivatives of its own, which would take the fifth of the
//! base.
//!
//! **Joints.** A line of the base across which its derivatives of the order k may jump is, beyond the box along the
//! line, one across which those of the order k − 1 of the surface may: there a derivative of S holds one of the base
//! one order higher. Where the twist of the base jumps across such a line (a joint of the order 2, e.g. where the
//! curvature of the spine of a sweep jumps inside the box), S_u or S_v beyond the box jumps by the distance times the
//! jump of the twist, and with it the tangent plane: the surface is C1 inside the box and across its rim, not beyond
//! it across such a line ([`SurfaceEval::singularities`] names it with the order 1).
//!
//! **Enclosures.** Over a region the surface is taken part by part ([`Part`]): inside the box, beyond a side, beyond a
//! corner. The part inside is the base over it. A part beyond a side is S = B(c) + t · B_k(c) with c on a segment of
//! the rim and t in a range; its box, normals and derivatives come from those of the base over that segment by interval
//! arithmetic, the derivatives of the base along the segment in the centred form about its middle
//! ([`Range::centred_coordinates`]), for the enclosures of the first order span by span of the base along the segment
//! ([`StraightSurface::pieces`]). On a part beyond a corner S is bilinear in (a, b) and S_u × S_v is affine (the term
//! a · b · B_uv × B_uv vanishes), so both lie in the hulls of their values at the corners of the part. Where the base
//! bounds nothing over a segment, the part bounds nothing either: the whole space, every direction, no bound.

use std::cmp::Ordering;
use std::fmt;
use std::sync::Arc;

use pm_numerics::{
    Box2, Box3, Comparison, LowerBound, Range, Transform, UpperBound, Vec2, Vec3, compare_exact, compare_parameters,
    cross_of_ranges, is_sliver, larger_exact, smaller_exact, total_order_key,
};

use crate::analytic_box::{box3, dot3, plus3, ranges3, times3, union3};
use crate::approximation::{HigherDerivativeBounds, half_widths, second_derivative_bounds};
use crate::bernstein::{Patch, cone_of_box, cone_of_ranges};
use crate::curve::Curve;
use crate::derivatives::{FOURTH_DERIVATIVES, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{Domain, ParameterAxis};
use crate::eval::{DerivativeEnclosures, SurfaceEval};
use crate::line2::Line2;
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::singularity::{C1_JOINT_ORDER, Singularity, SingularityKind, across, canonical, lines_in};
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;

/// The order of the twist B_uv, the highest derivative of the base the surface takes beyond a corner of the box.
/// Follows from the definition.
const TWIST_ORDER: usize = 2;

/// The surface that is its base inside a box of the parameters and runs straight on beside it (see the module).
///
/// Invariant: `over` is finite and not empty and lies in the domain of the base, within the ends beyond which the base
/// is not evaluated ([`Surface::held_at_ends`]); in a direction in which the base is periodic `straight` is false and
/// `over` is one period [0, P], which nothing reads; in the others `straight` is true. The base is none of the analytic
/// types (plane, cylinder, cone, sphere, torus), which run on as themselves, and no straight surface (the straight
/// continuation of one is that of its base beside the box clamped into its box, the same surface); it has fourth
/// derivatives at every point and no pole. Established by [`StraightSurface::beside`]. Beyond the box the surface may
/// fold where its parameter lines cross; its regularity where it is used is a precondition its creator establishes
/// ([`Surface::can_fold`]).
///
/// # Cost
/// The base, cheap to clone, and 40 bytes, behind the `Arc` of [`Surface::Straight`]. An evaluation inside the box is
/// one of the base; beyond a side one of the base at the rim one order higher, beyond a corner one up to the twist, and
/// O(1) arithmetic.
#[derive(Clone, Debug, PartialEq)]
pub struct StraightSurface {
    base: Surface,
    over: Box2,
    straight: [bool; 2],
}

/// A piece of the range of a region along one direction on which the surface has one form: inside the box, or beyond
/// one of its ends.
#[derive(Clone, Copy, Debug)]
struct Segment {
    lo: f64,
    hi: f64,
    /// The end of the box beyond which the piece lies; none inside the box and in a periodic direction.
    rim: Option<f64>,
}

impl Segment {
    /// The places of the base the piece takes: its range inside the box, the end beyond it.
    fn places(&self) -> (f64, f64) {
        match self.rim {
            Some(end) => (end, end),
            None => (self.lo, self.hi),
        }
    }

    /// The distances from the end of the box beyond which the piece lies, rounded outward; none inside.
    fn offsets(&self) -> Option<Range> {
        self.rim
            .map(|end| Range::new(self.lo, self.hi).minus(Range::point(end)))
    }

    /// Whether the piece is wider than the parameter resolution: a narrower one beside another is the rounding of a
    /// range that ends at an end of the box.
    fn is_wide(&self) -> bool {
        compare_parameters(self.lo, self.hi) == Comparison::Less
    }
}

/// At most three segments of a direction, and how many of them there are.
type Segments = ([Segment; 3], usize);

/// A part of a region on which the surface has one form: inside the box, beyond a side or beyond a corner.
#[derive(Clone, Copy, Debug)]
struct Part {
    /// The part of the region.
    region: Box2,
    /// The places of the base it takes: itself inside the box, a segment of the rim beyond a side, a corner of the box
    /// beyond a corner.
    rim: Box2,
    /// Per direction the distances from the end of the box beyond which the part lies; none where it lies inside the
    /// box along that direction.
    offsets: [Option<Range>; 2],
}

impl Part {
    /// The part of the segment `u` along u and `v` along v.
    fn of(u: Segment, v: Segment) -> Part {
        let ((u0, u1), (v0, v1)) = (u.places(), v.places());
        Part {
            region: Box2::new(Vec2::new(u.lo, v.lo), Vec2::new(u.hi, v.hi)),
            rim: Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)),
            offsets: [u.offsets(), v.offsets()],
        }
    }
}

/// The base along the segment of the rim of the box that a part beyond one side takes: its derivatives up to the
/// second order at the middle of the segment, and bounds over the segment of its derivatives up to the third order
/// (entry (m, n) of ∂uᵐ ∂vⁿ B), ∞ where the base gives none.
struct Rim {
    at: SurfaceDerivatives,
    bounds: [[UpperBound; MAX_DERIVATIVE_ORDER + 1]; MAX_DERIVATIVE_ORDER + 1],
    /// Those the base gives of its third and fourth derivatives over the segment.
    higher: Option<HigherDerivativeBounds>,
    /// How far the segment reaches from its middle along the direction it runs along, at most.
    reach: UpperBound,
    /// The direction the segment runs along, the one in which the part lies inside the box: 0 for u, 1 for v.
    runs: usize,
}

impl Rim {
    /// The base along `segment`, a segment of the rim running along `runs`.
    ///
    /// # Cost
    /// The second derivatives of the base at the middle and its bounds of the first and the higher derivatives over the
    /// segment.
    fn of(base: &Surface, segment: Box2, runs: usize) -> Rim {
        let middle = segment.center();
        let at = base.derivatives(middle.x, middle.y, TWIST_ORDER);
        let (reach_u, reach_v) = half_widths(segment, middle);
        let mut bounds = [[UpperBound::INFINITY; MAX_DERIVATIVE_ORDER + 1]; MAX_DERIVATIVE_ORDER + 1];
        if let Some(first) = base.derivative_bounds(segment) {
            (bounds[1][0], bounds[0][1]) = (UpperBound::new(first.x), UpperBound::new(first.y));
        }
        let higher = base.higher_derivative_bounds(segment);
        if let Some(h) = higher {
            let [uu, uv, vv] = second_derivative_bounds(&at, h.third, reach_u, reach_v).map(UpperBound::new);
            (bounds[2][0], bounds[1][1], bounds[0][2]) = (uu, uv, vv);
            for (i, bound) in h.third.into_iter().enumerate() {
                bounds[i][MAX_DERIVATIVE_ORDER - i] = bound;
            }
        }
        Rim {
            at,
            bounds,
            higher,
            reach: if runs == 0 { reach_u } else { reach_v },
            runs,
        }
    }

    /// The coordinate ranges of the derivative of the base across the rim of a part beyond the box along `along` (0 for
    /// u, 1 for v) over the segment: B_u or B_v ([`Rim::ranges`]).
    fn across(&self, along: usize) -> [Range; 3] {
        if along == 0 {
            self.ranges(1, 0)
        } else {
            self.ranges(0, 1)
        }
    }

    /// The coordinate ranges of S_u and S_v over a part beyond the box along `along` at the distances `by` from its
    /// end: along it that of the base, across it that plus the distances times the twist (see the module).
    fn tangents(&self, along: usize, by: Range) -> [[Range; 3]; 2] {
        let mut tangents = [self.ranges(1, 0), self.ranges(0, 1)];
        let across = 1 - along;
        tangents[across] = plus3(tangents[across], times3(by, self.ranges(1, 1)));
        tangents
    }

    /// The cone of the normals S_u × S_v over a part beyond the box along `along` (0 for u, 1 for v) at the distances
    /// `by` from its end, the narrower of two that both hold them. One is that of the box of S_u × S_v from the ranges
    /// of the derivatives ([`Rim::tangents`], [`cone_of_ranges`]). The other is `at_rim`, the cone of the base over the
    /// segment, which holds the normals N₀ = B_u × B_v at the distance 0, widened by the turn the distance adds: S_u ×
    /// S_v = N₀ + t · N₁ with N₁ = B_u × B_uv beyond u and B_uv × B_v beyond v, and a vector within w = |t| · |N₁| of
    /// N₀ deviates from its direction by at most arcsin(w / |N₀|). |N₁| is bounded by the product of the bounds of its
    /// factors, |N₀| from below by its value at the middle of the segment less the bound of its change along it (B_uv ×
    /// B_v + B_u × B_vv beyond u, B_uu × B_v + B_u × B_uv beyond v) times the reach; every direction where |N₀| does
    /// not exceed w. The box is narrower far from the rim, the widened cone near it, where it is the cone of the base.
    fn normal_cone(&self, along: usize, by: Range, at_rim: NormalCone) -> NormalCone {
        let [su, sv] = self.tangents(along, by);
        let boxed = cone_of_ranges(su, sv);
        let b = &self.bounds;
        let (turned, change) = if along == 0 {
            (b[1][0] * b[1][1], b[1][1] * b[0][1] + b[1][0] * b[0][2])
        } else {
            (b[1][1] * b[0][1], b[2][0] * b[0][1] + b[1][0] * b[1][1])
        };
        let moved = UpperBound::new(by.largest_magnitude()) * turned;
        let middle = cross_of_ranges(point(self.at.at(1, 0)), point(self.at.at(0, 1)));
        let least = LowerBound::length_over(middle).minus(change * self.reach);
        let widened = if moved.is_finite() && least.exceeds(moved) && !at_rim.is_all() {
            let turn = UpperBound::arcsine(moved.over(least));
            NormalCone::rounded(at_rim.axis(), at_rim.half_angle() + turn.value())
        } else {
            NormalCone::all()
        };
        match compare_exact(
            widened.half_angle(),
            boxed.half_angle(),
            "the angles of two cones that both hold every normal, the narrower of which is kept; a tie keeps either",
        ) {
            Ordering::Less => widened,
            Ordering::Equal | Ordering::Greater => boxed,
        }
    }

    /// The coordinate ranges of ∂uᵐ ∂vⁿ B over the segment, 1 ≤ m + n ≤ 2: its value at the middle within its
    /// derivative along the segment times the reach, met with its own bound ([`Range::centred_coordinates`]).
    fn ranges(&self, m: usize, n: usize) -> [Range; 3] {
        let (dm, dn) = if self.runs == 0 { (1, 0) } else { (0, 1) };
        Range::centred_coordinates(
            Some(self.at.at(m, n)),
            self.bounds[m][n],
            self.bounds[m + dm][n + dn],
            self.reach,
        )
    }
}

/// The terms of the derivative ∂ᵖ of S along one direction: where (u, v) lies beyond the box along it at the distance t
/// from its end (`offset`), ∂ᵖ S is ∂ᵖ B + t · ∂ᵖ⁺¹ B for p = 0, ∂ B for p = 1 and 0 above; inside, ∂ᵖ B. The orders of
/// the derivatives of the base along that direction with their factors, and how many there are.
fn terms(p: usize, offset: Option<f64>) -> ([(usize, f64); 2], usize) {
    match (offset, p) {
        (None, _) => ([(p, 1.0), (p, 0.0)], 1),
        (Some(t), 0) => ([(0, 1.0), (1, t)], 2),
        (Some(_), 1) => ([(1, 1.0), (1, 0.0)], 1),
        (Some(_), _) => ([(0, 0.0), (0, 0.0)], 0),
    }
}

/// The four corners of the offsets `by` of a part beyond a corner, in the order (lo, lo), (hi, lo), (lo, hi), (hi, hi).
fn corners(by: [Range; 2]) -> [(f64, f64); 4] {
    let ([a0, a1], [b0, b1]) = ([by[0].lo(), by[0].hi()], [by[1].lo(), by[1].hi()]);
    [(a0, b0), (a1, b0), (a0, b1), (a1, b1)]
}

/// The coordinate ranges of the vector `v`, a value taken as exact.
fn point(v: Vec3) -> [Range; 3] {
    Range::coordinates_of(v)
}

impl StraightSurface {
    /// The surface that is `base` over the box `over` of its parameters and runs straight on beside it (see the
    /// module).
    ///
    /// # Parameters
    /// - `base`: the surface continued.
    /// - `over`: the box of the parameters within which the surface is the base, e.g. the box of a face on it; cut to
    ///   the
    ///   domain of the base and to its held ends ([`Surface::held_at_ends`]). Ignored in a direction in which the base
    ///   is periodic.
    ///
    /// # Returns
    /// The surface, or nothing where `base` is none to continue straight: a plane, a cylinder, a cone, a sphere and a
    /// torus, which run on as themselves; a surface without fourth derivatives
    /// ([`SurfaceEval::has_fourth_derivatives`]), whose continuation would have no third derivatives beyond the box; a
    /// surface with a pole, along which the continuation would run through the point; and where `over` lies outside the
    /// domain of the base. On a straight surface, the straight continuation of its base beside `over` clamped into its
    /// box, which is the same surface.
    ///
    /// # Preconditions
    /// `over` is finite and not empty.
    ///
    /// # Cost
    /// The domain and the held ends of the base over `over`, and what the base needs to name its poles.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Curve, ExtrusionSurface, KnotVector, NurbsCurve, StraightSurface, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A parabola y = x² in the plane z = 0 over x in [−1, 1], extruded along z.
    /// let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
    /// let points = vec![Vec3::new(-1.0, 1.0, 0.0), Vec3::new(0.0, -1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)];
    /// let profile = Curve::Nurbs(Arc::new(NurbsCurve::new(knots, points, Vec::new()).expect("regular")));
    /// let base = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
    /// let over = Box2::new(Vec2::new(0.25, 0.0), Vec2::new(0.75, 1.0));
    /// let straight = StraightSurface::beside(base.clone(), over).expect("an extrusion of a spline runs on straight");
    /// // Inside the box it is the base; beyond u = 0.75 it runs on along the tangent there, (1, 1, 0) per 1/2 of u.
    /// assert_eq!(straight.eval(0.5, 0.5), base.eval(0.5, 0.5));
    /// let p = straight.eval(1.0, 0.5);
    /// let expected = base.eval(0.75, 0.5) + Vec3::new(2.0, 2.0, 0.0) * 0.25;
    /// assert!((p - expected).length() < 1e-14);
    /// ```
    pub fn beside(base: Surface, over: Box2) -> Option<StraightSurface> {
        assert!(
            over.is_finite() && !over.is_empty(),
            "a surface runs straight on beside a finite box that is not empty, got {over:?}"
        );
        if let Surface::Straight(inner) = &base {
            return StraightSurface::beside(inner.base.clone(), inner.clamped(over));
        }
        if base.is_analytic() || !base.has_fourth_derivatives() || !base.poles().is_empty() {
            return None;
        }
        let (pu, pv) = base.periods();
        let range = |k: usize, period: Option<f64>| match period {
            Some(p) => (0.0, p),
            None => (over.min.component(k), over.max.component(k)),
        };
        let ((u0, u1), (v0, v1)) = (range(0, pu), range(1, pv));
        let domain = base.domain(Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))).range;
        if domain.is_empty() {
            return None;
        }
        let over = base.held_at_ends(domain);
        if over.is_empty() {
            return None;
        }
        Some(StraightSurface {
            base,
            over,
            straight: [pu.is_none(), pv.is_none()],
        })
    }

    /// The surface continued.
    pub fn base(&self) -> &Surface {
        &self.base
    }

    /// The box within which the surface is its base; in a direction in which the base is periodic one period, which the
    /// surface does not read.
    pub fn over(&self) -> Box2 {
        self.over
    }

    /// `region` clamped into the box in every direction in which the base is not periodic: the places of the base the
    /// surface takes over `region`.
    ///
    /// # Preconditions
    /// `region` is not empty.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn clamped(&self, region: Box2) -> Box2 {
        let clamp = |p: Vec2| {
            let along = |k: usize| self.place(k, p.component(k)).0;
            Vec2::new(along(0), along(1))
        };
        Box2::new(clamp(region.min), clamp(region.max))
    }

    /// The box `b` cut at the ends beyond which the surface is not evaluated ([`Surface::held_at_ends`]): none in a
    /// direction in which it runs straight, where it evaluates the base only inside its box; those of the base in a
    /// periodic one, over the places of the base the surface takes ([`StraightSurface::clamped`]).
    ///
    /// # Cost
    /// That of the base where a direction is periodic; O(1) otherwise.
    pub fn held_at_ends(&self, b: Box2) -> Box2 {
        if b.is_empty() || self.straight == [true, true] {
            return b;
        }
        let held = self.base.held_at_ends(self.clamped(b));
        if held.is_empty() {
            return held;
        }
        let pick = |k: usize| {
            let from = if self.straight[k] { &b } else { &held };
            (from.min.component(k), from.max.component(k))
        };
        let ((u0, u1), (v0, v1)) = (pick(0), pick(1));
        Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
    }

    /// The place of the box nearest to the coordinate `x` along the direction `k`, and the distance of `x` from it
    /// where `x` lies beyond the box; `x` itself inside the box and in a periodic direction.
    fn place(&self, k: usize, x: f64) -> (f64, Option<f64>) {
        if !self.straight[k] {
            return (x, None);
        }
        let (lo, hi) = (self.over.min.component(k), self.over.max.component(k));
        if compare_exact(
            x,
            lo,
            "a parameter against an end of the box, beyond which the surface runs straight; on it, the base",
        ) == Ordering::Less
        {
            (lo, Some(x - lo))
        } else if compare_exact(
            x,
            hi,
            "a parameter against an end of the box, beyond which the surface runs straight; on it, the base",
        ) == Ordering::Greater
        {
            (hi, Some(x - hi))
        } else {
            (x, None)
        }
    }

    /// The place of the box nearest to (u, v) and the distances from it per direction beyond the box
    /// ([`StraightSurface::place`]).
    fn nearest(&self, u: f64, v: f64) -> (Vec2, [Option<f64>; 2]) {
        let ((cu, a), (cv, b)) = (self.place(0, u), self.place(1, v));
        (Vec2::new(cu, cv), [a, b])
    }

    /// Whether `region` lies inside the box in every direction in which the surface runs straight: there it is the
    /// base.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn holds(&self, region: Box2) -> bool {
        let (_, low) = self.nearest(region.min.x, region.min.y);
        let (_, high) = self.nearest(region.max.x, region.max.y);
        low.iter().chain(&high).all(Option::is_none)
    }

    /// The segments of the range [lo, hi] along the direction `k`: before the box, inside it and beyond it, each where
    /// the range reaches it. A range that reaches beyond an end of the box has no segment of a single place at that
    /// end inside it: its points are those of the segment beyond at the distance 0.
    fn segments(&self, k: usize, lo: f64, hi: f64) -> Segments {
        let whole = Segment { lo, hi, rim: None };
        let mut out = [whole; 3];
        if !self.straight[k] {
            return (out, 1);
        }
        let (start, end) = (self.over.min.component(k), self.over.max.component(k));
        let mut count = 0;
        let before = compare_exact(
            lo,
            start,
            "an end of a range of a region against an end of the box, at which the surface changes its form",
        ) == Ordering::Less;
        let after = compare_exact(
            hi,
            end,
            "an end of a range of a region against an end of the box, at which the surface changes its form",
        ) == Ordering::Greater;
        if before {
            let hi = smaller_exact(
                hi,
                start,
                "an end of a range of a region against an end of the box, at which the surface changes its form",
            );
            out[count] = Segment {
                lo,
                hi,
                rim: Some(start),
            };
            count += 1;
        }
        let (from, to) = (
            larger_exact(
                lo,
                start,
                "an end of a range of a region against an end of the box, at which the surface changes its form",
            ),
            smaller_exact(
                hi,
                end,
                "an end of a range of a region against an end of the box, at which the surface changes its form",
            ),
        );
        let inside = match compare_exact(
            from,
            to,
            "an end of a range of a region against an end of the box, at which the surface changes its form",
        ) {
            Ordering::Less => true,
            Ordering::Equal => !before && !after,
            Ordering::Greater => false,
        };
        if inside {
            out[count] = Segment {
                lo: from,
                hi: to,
                rim: None,
            };
            count += 1;
        }
        if after {
            let lo = larger_exact(
                lo,
                end,
                "an end of a range of a region against an end of the box, at which the surface changes its form",
            );
            out[count] = Segment { lo, hi, rim: Some(end) };
            count += 1;
        }
        (out, count)
    }

    /// The parts of `region` on which the surface has one form ([`Part`]), at most nine, without allocation.
    fn parts(&self, region: Box2) -> impl Iterator<Item = Part> {
        let (us, nu) = self.segments(0, region.min.x, region.max.x);
        let (vs, nv) = self.segments(1, region.min.y, region.max.y);
        us.into_iter()
            .take(nu)
            .flat_map(move |u| vs.into_iter().take(nv).map(move |v| Part::of(u, v)))
    }

    /// The parts of `region` ([`StraightSurface::parts`]) with each part beyond a side divided at the boundaries of the
    /// spans of the base along its segment of the rim ([`SurfaceEval::spans`]): within a span the base has the bounds
    /// of its higher derivatives, from which those of its first and second derivatives along the segment come, and
    /// the first derivatives of the surface are continuous across the boundaries. For the enclosures of the first
    /// order, which hold over the union of the pieces; not for those of the higher derivatives, which may jump there.
    ///
    /// # Cost
    /// The spans of the base over each segment of the rim; an allocation of the pieces.
    fn pieces(&self, region: Box2) -> Vec<Part> {
        let mut out = Vec::new();
        for part in self.parts(region) {
            let runs = match part.offsets {
                [Some(_), None] => 1,
                [None, Some(_)] => 0,
                [None, None] | [Some(_), Some(_)] => {
                    out.push(part);
                    continue;
                }
            };
            let (us, vs) = self.base.spans(part.rim);
            let bounds = if runs == 0 { us } else { vs };
            if bounds.len() < 2 {
                out.push(part);
                continue;
            }
            for w in bounds.windows(2) {
                let narrowed = |b: Box2| Box2::new(b.min.with_component(runs, w[0]), b.max.with_component(runs, w[1]));
                out.push(Part {
                    region: narrowed(part.region),
                    rim: narrowed(part.rim),
                    offsets: part.offsets,
                });
            }
        }
        out
    }

    /// Whether `region` reaches across an end of the box in u and in v, farther than the parameter resolution on both
    /// sides: there the second derivatives of the surface jump within it.
    fn straddles(&self, region: Box2) -> [bool; 2] {
        let wide = |(segments, count): Segments| segments[..count].iter().filter(|s| s.is_wide()).count() > 1;
        [
            wide(self.segments(0, region.min.x, region.max.x)),
            wide(self.segments(1, region.min.y, region.max.y)),
        ]
    }

    /// The point and the partial derivatives up to `order` at (u, v) beyond the box, from the derivatives of the base
    /// at the nearest place of the box `c` up to the order `order` + 1 beyond a side and up to the twist beyond a
    /// corner, with the distances `offsets` ([`terms`]).
    ///
    /// # Preconditions
    /// At least one distance is given; `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    fn derivatives_beyond(&self, c: Vec2, offsets: [Option<f64>; 2], order: usize) -> SurfaceDerivatives {
        let need = if offsets.iter().all(Option::is_some) {
            TWIST_ORDER
        } else {
            order + 1
        };
        let at = self.base.derivatives(c.x, c.y, need.min(MAX_DERIVATIVE_ORDER));
        let fourth = if need > MAX_DERIVATIVE_ORDER {
            self.base
                .fourth_derivatives(c.x, c.y)
                .expect("the base of a straight surface has fourth derivatives")
        } else {
            [Vec3::ZERO; FOURTH_DERIVATIVES]
        };
        let partial = |m: usize, n: usize| {
            if m + n == NEXT_DERIVATIVE_ORDER {
                fourth[m]
            } else {
                at.at(m, n)
            }
        };
        let mut d = SurfaceDerivatives::new(order);
        for k in 0..=order {
            for p in 0..=k {
                let q = k - p;
                let ((along_u, nu), (along_v, nv)) = (terms(p, offsets[0]), terms(q, offsets[1]));
                let mut sum = Vec3::ZERO;
                for &(m, fm) in &along_u[..nu] {
                    for &(n, fnv) in &along_v[..nv] {
                        sum = sum + partial(m, n) * (fm * fnv);
                    }
                }
                d.set(p, q, sum);
            }
        }
        d
    }

    /// The derivatives up to the twist at the corner `c` of the box a part beyond a corner takes.
    fn at_corner(&self, c: Vec2) -> SurfaceDerivatives {
        self.base.derivatives(c.x, c.y, TWIST_ORDER)
    }

    /// Of a part beyond a side: the direction beyond which it lies (0 for u, 1 for v), the distances from the end of
    /// the box and the base along the segment of the rim; empty for any other part.
    fn side(&self, part: &Part) -> Option<(usize, Range, Rim)> {
        let (along, by) = match part.offsets {
            [Some(by), None] => (0, by),
            [None, Some(by)] => (1, by),
            [None, None] | [Some(_), Some(_)] => return None,
        };
        Some((along, by, Rim::of(&self.base, part.rim, 1 - along)))
    }

    /// The box of the points of `part`.
    fn part_box(&self, part: &Part) -> [Range; 3] {
        match part.offsets {
            [None, None] => ranges3(&self.base.bounding_box(part.region)),
            [Some(_), None] | [None, Some(_)] => {
                let (along, by, rim) = self.side(part).expect("a part beyond a side");
                plus3(
                    ranges3(&self.base.bounding_box(part.rim)),
                    times3(by, rim.across(along)),
                )
            }
            [Some(a), Some(b)] => {
                let d = self.at_corner(part.rim.min);
                corners([a, b])
                    .map(|(a, b)| corner_point(&d, a, b))
                    .into_iter()
                    .reduce(union3)
                    .expect("four corners")
            }
        }
    }

    /// The cone of the normals over `part`.
    fn part_cone(&self, part: &Part) -> NormalCone {
        match part.offsets {
            [None, None] => self.base.normal_cone(part.region),
            [Some(_), None] | [None, Some(_)] => {
                let (along, by, rim) = self.side(part).expect("a part beyond a side");
                rim.normal_cone(along, by, self.base.normal_cone(part.rim))
            }
            [Some(a), Some(b)] => {
                let d = self.at_corner(part.rim.min);
                let normals = corners([a, b])
                    .map(|(a, b)| {
                        let (su, sv) = corner_tangents(&d, a, b);
                        cross_of_ranges(su, sv)
                    })
                    .into_iter()
                    .reduce(union3)
                    .expect("four corners");
                cone_of_box(box3(normals))
            }
        }
    }

    /// Bounds of |S_u| and |S_v| over `part`; empty where the base bounds nothing over what the part takes of it.
    fn part_derivative_bounds(&self, part: &Part) -> Option<[UpperBound; 2]> {
        match part.offsets {
            [None, None] => {
                let b = self.base.derivative_bounds(part.region)?;
                Some([UpperBound::new(b.x), UpperBound::new(b.y)])
            }
            [Some(_), None] | [None, Some(_)] => {
                let (along, by, rim) = self.side(part).expect("a part beyond a side");
                let mut bounds = [rim.bounds[1][0], rim.bounds[0][1]];
                let twist = rim.bounds[1][1];
                if !(bounds[0].is_finite() && bounds[1].is_finite() && twist.is_finite()) {
                    return None;
                }
                let across = 1 - along;
                let turned = bounds[across] + UpperBound::new(by.largest_magnitude()) * twist;
                bounds[across] = turned.smaller(UpperBound::length_over(rim.tangents(along, by)[across]));
                Some(bounds)
            }
            [Some(a), Some(b)] => {
                let d = self.at_corner(part.rim.min);
                let mut bounds = [UpperBound::ZERO; 2];
                for (a, b) in corners([a, b]) {
                    let (su, sv) = corner_tangents(&d, a, b);
                    bounds = [
                        bounds[0].larger(UpperBound::length_over(su)),
                        bounds[1].larger(UpperBound::length_over(sv)),
                    ];
                }
                Some(bounds)
            }
        }
    }

    /// Bounds of the third and the fourth derivatives over `part` ([`HigherDerivativeBounds`]); empty where the base
    /// bounds nothing over what the part takes of it.
    fn part_higher_bounds(&self, part: &Part) -> Option<HigherDerivativeBounds> {
        let zero = HigherDerivativeBounds {
            third: [UpperBound::ZERO; MAX_DERIVATIVE_ORDER + 1],
            fourth: [UpperBound::ZERO; FOURTH_DERIVATIVES],
        };
        match part.offsets {
            [None, None] => self.base.higher_derivative_bounds(part.region),
            [Some(_), None] | [None, Some(_)] => {
                let (along, by, rim) = self.side(part).expect("a part beyond a side");
                let base = rim.higher?;
                // Entry i of the third and the fourth ones counts the derivatives along u; beyond in v the count along
                // v is the one that is 0 or 1.
                let third = |i: usize| if along == 0 { i } else { MAX_DERIVATIVE_ORDER - i };
                let fourth = |i: usize| if along == 0 { i } else { NEXT_DERIVATIVE_ORDER - i };
                let distance = UpperBound::new(by.largest_magnitude());
                let mut b = zero;
                b.third[third(0)] = base.third[third(0)] + distance * base.fourth[fourth(1)];
                b.third[third(1)] = base.third[third(1)];
                b.fourth[fourth(0)] = UpperBound::INFINITY;
                b.fourth[fourth(1)] = base.fourth[fourth(1)];
                Some(b)
            }
            [Some(_), Some(_)] => Some(zero),
        }
    }

    /// The extent along `d` of the points of `part`.
    fn part_extent(&self, part: &Part, d: Vec3) -> Range {
        match part.offsets {
            [None, None] => {
                let (lo, hi) = self.base.extent_along(part.region, d);
                Range::new(lo, hi)
            }
            [Some(_), None] | [None, Some(_)] => {
                let (along, by, rim) = self.side(part).expect("a part beyond a side");
                let (lo, hi) = self.base.extent_along(part.rim, d);
                Range::new(lo, hi).plus(by.times(dot3(d, rim.across(along))))
            }
            [Some(a), Some(b)] => {
                let at = self.at_corner(part.rim.min);
                corners([a, b])
                    .map(|(a, b)| dot3(d, corner_point(&at, a, b)))
                    .into_iter()
                    .reduce(Range::union)
                    .expect("four corners")
            }
        }
    }

    /// The boundaries of the spans along the direction `k` over `region` ([`SurfaceEval::spans`]), from those of the
    /// base over the places the surface takes, `of_base`: in a periodic direction those; otherwise the ends of the
    /// region, the ends of the box and the boundaries of the base between them, without slivers.
    fn spans_along(&self, k: usize, region: Box2, of_base: Vec<f64>) -> Vec<f64> {
        if !self.straight[k] {
            return of_base;
        }
        let (lo, hi) = (region.min.component(k), region.max.component(k));
        let within = |x: &f64| {
            compare_exact(*x, lo, "a boundary of a span against the ends of the region") == Ordering::Greater
                && compare_exact(*x, hi, "a boundary of a span against the ends of the region") == Ordering::Less
        };
        let inner = match of_base.as_slice() {
            [_, inner @ .., _] => inner.to_vec(),
            [_] | [] => Vec::new(),
        };
        let mut inner: Vec<f64> = inner
            .into_iter()
            .chain([self.over.min.component(k), self.over.max.component(k)])
            .filter(within)
            .collect();
        inner.sort_by_key(|&x| total_order_key(x));
        let mut spans = vec![lo];
        for x in inner {
            let last = *spans.last().expect("the start is there");
            if !is_sliver(last, x) && !is_sliver(x, hi) {
                spans.push(x);
            }
        }
        spans.push(hi);
        spans
    }

    /// The parameter line `line` of this surface as a curve on it, closing with `period` where the surface repeats
    /// along it.
    fn line_on(&self, line: Line2, period: Option<f64>) -> Curve {
        let surface = Surface::Straight(Arc::new(self.clone()));
        let pcurve = PCurve::Line2(line);
        Curve::Surface(Arc::new(match period {
            Some(period) => SurfaceCurve::closing(surface, pcurve, period),
            None => SurfaceCurve::new(surface, pcurve),
        }))
    }
}

/// The coordinate ranges of S = B + a · B_u + b · B_v + a · b · B_uv at the distances (a, b) beyond a corner, from the
/// derivatives `d` of the base there, rounded outward.
fn corner_point(d: &SurfaceDerivatives, a: f64, b: f64) -> [Range; 3] {
    let (a, b) = (Range::point(a), Range::point(b));
    plus3(
        plus3(point(d.at(0, 0)), times3(a, point(d.at(1, 0)))),
        plus3(times3(b, point(d.at(0, 1))), times3(a.times(b), point(d.at(1, 1)))),
    )
}

/// The coordinate ranges of S_u = B_u + b · B_uv and S_v = B_v + a · B_uv at the distances (a, b) beyond a corner,
/// from the derivatives `d` of the base there, rounded outward.
fn corner_tangents(d: &SurfaceDerivatives, a: f64, b: f64) -> ([Range; 3], [Range; 3]) {
    let twist = point(d.at(1, 1));
    (
        plus3(point(d.at(1, 0)), times3(Range::point(b), twist)),
        plus3(point(d.at(0, 1)), times3(Range::point(a), twist)),
    )
}

impl SurfaceEval for StraightSurface {
    /// Inside the box the point of the base; beyond it the formula from the derivatives of the base at the nearest
    /// place of the box.
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        match self.nearest(u, v) {
            (_, [None, None]) => self.base.eval(u, v),
            (c, offsets) => self.derivatives_beyond(c, offsets, 0).at(0, 0),
        }
    }

    /// Inside the box those of the base; beyond it those of the formula from the derivatives of the base at the
    /// nearest place of the box one order higher (see the module), the third ones from its fourth derivatives.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        match self.nearest(u, v) {
            (_, [None, None]) => self.base.derivatives(u, v, order),
            (c, offsets) => self.derivatives_beyond(c, offsets, order),
        }
    }

    /// Inside the box that of the base; beyond it that of S_u × S_v.
    fn normal(&self, u: f64, v: f64) -> Vec3 {
        match self.nearest(u, v) {
            (_, [None, None]) => self.base.normal(u, v),
            (c, offsets) => self
                .derivatives_beyond(c, offsets, 1)
                .normal()
                .expect("a straight surface is regular where it is used"),
        }
    }

    /// Inside the box that of the base; beyond it |S_u × S_v|.
    fn area_density(&self, u: f64, v: f64) -> f64 {
        match self.nearest(u, v) {
            (_, [None, None]) => self.base.area_density(u, v),
            (c, offsets) => {
                let d = self.derivatives_beyond(c, offsets, 1);
                d.at(1, 0).cross(d.at(0, 1)).length()
            }
        }
    }

    /// Inside the box those of the base; beyond it the derivatives of the formula with |S_u × S_v| of them.
    fn derivatives_and_area_density(&self, u: f64, v: f64) -> (SurfaceDerivatives, f64) {
        match self.nearest(u, v) {
            (_, [None, None]) => self.base.derivatives_and_area_density(u, v),
            (c, offsets) => {
                let d = self.derivatives_beyond(c, offsets, 1);
                let density = d.at(1, 0).cross(d.at(0, 1)).length();
                (d, density)
            }
        }
    }

    /// Those of the base.
    fn periods(&self) -> (Option<f64>, Option<f64>) {
        self.base.periods()
    }

    /// The whole request: in a direction in which it runs straight the surface goes on by its formula without an end,
    /// in a periodic one the base has none. Where its parameter lines cross beyond the box it folds, which its creator
    /// excludes where it is used.
    fn domain(&self, within: Box2) -> Domain {
        Domain::unlimited(within)
    }

    /// That of the base, grown to hold the box.
    fn defined_region(&self) -> Option<Box2> {
        self.base.defined_region().map(|r| r.union(&self.over))
    }

    /// The union of the boxes of its parts (see the module), beyond a side span by span of the base along the rim
    /// ([`StraightSurface::pieces`]): inside the box that of the base; beyond a side the box of the base over the
    /// segment of the rim plus the distances times the ranges of the derivative of the base across the rim over it;
    /// beyond a corner the hull of the points at the corners of the part. Each shrinks with the part, beyond a side by
    /// the reach of the twist of the base along the segment times the distance.
    ///
    /// # Cost
    /// Per part that of the base over it, beyond a side over its segment of the rim, with its spans there.
    fn bounding_box(&self, region: Box2) -> Box3 {
        let ranges = self
            .pieces(region)
            .iter()
            .map(|part| self.part_box(part))
            .reduce(union3)
            .expect("a region has a part");
        box3(ranges)
    }

    /// The cones of its parts merged ([`NormalCone::merged`]), beyond a side span by span of the base along the rim
    /// ([`StraightSurface::pieces`]): inside the box that of the base; beyond a side the narrower of the cone of the
    /// box of S_u × S_v from the ranges of the derivatives of the base over the segment of the rim and the cone of the
    /// base there widened by the turn the distance adds ([`Rim::normal_cone`]); beyond a corner that of the hull of S_u
    /// × S_v at the corners of the part, where it is affine in the distances.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        self.pieces(region)
            .iter()
            .map(|part| self.part_cone(part))
            .reduce(|all, cone| all.merged(&cone))
            .expect("a region has a part")
    }

    /// The union of the extents of its parts along `d`, as for the box ([`StraightSurface::pieces`]), met with the
    /// extent of the box.
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        let parts = self
            .pieces(region)
            .iter()
            .map(|part| self.part_extent(part, d))
            .reduce(Range::union)
            .expect("a region has a part");
        let (lo, hi) = self.bounding_box(region).extent_along(d);
        let boxed = Range::new(lo, hi);
        parts.meet_exact(boxed).unwrap_or(boxed).ends()
    }

    /// The largest over its parts, beyond a side span by span of the base along the rim ([`StraightSurface::pieces`]),
    /// since the first derivatives are continuous across the boundaries: inside the box those of the base; beyond a
    /// side, along the side that of the base over the segment of the rim, across it that plus the distance times the
    /// bound of the twist, or the length of the range of the derivative where less; beyond a corner the longest of the
    /// derivatives at the corners of the part, where each is affine in one distance. Empty where the base bounds
    /// nothing over what a part takes of it.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let mut largest = [UpperBound::ZERO; 2];
        for part in self.pieces(region) {
            let b = self.part_derivative_bounds(&part)?;
            largest = [largest[0].larger(b[0]), largest[1].larger(b[1])];
        }
        Some(Vec2::new(largest[0].value(), largest[1].value()))
    }

    /// The largest over its parts: inside the box those of the base; beyond a side in u, |∂v³ S| from |∂v³ B| plus the
    /// distance times |∂u ∂v³ B|, |∂u ∂v² S| from |∂u ∂v² B| and |∂u ∂v³ S| from |∂u ∂v³ B| over the segment of the
    /// rim, |∂v⁴ S| ∞ (it would take the fifth of the base) and the others 0; beyond a side in v alike; beyond a corner
    /// all 0. Where the region reaches across an end of the box in u, farther than the parameter resolution on both
    /// sides, S_uu jumps within it: |∂u³ S| is ∞, and every fourth one; in v alike with |∂v³ S|. Empty where the base
    /// bounds nothing over what a part takes of it.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        let mut largest = HigherDerivativeBounds {
            third: [UpperBound::ZERO; MAX_DERIVATIVE_ORDER + 1],
            fourth: [UpperBound::ZERO; FOURTH_DERIVATIVES],
        };
        for part in self.parts(region) {
            let b = self.part_higher_bounds(&part)?;
            largest.third = std::array::from_fn(|i| largest.third[i].larger(b.third[i]));
            largest.fourth = std::array::from_fn(|i| largest.fourth[i].larger(b.fourth[i]));
        }
        let [across_u, across_v] = self.straddles(region);
        if across_u {
            largest.third[MAX_DERIVATIVE_ORDER] = UpperBound::INFINITY;
        }
        if across_v {
            largest.third[0] = UpperBound::INFINITY;
        }
        if across_u || across_v {
            largest.fourth = [UpperBound::INFINITY; FOURTH_DERIVATIVES];
        }
        Some(largest)
    }

    /// Those of the base over a region inside the box; none over one that reaches beyond it.
    fn derivative_enclosures(&self, region: Box2) -> Option<DerivativeEnclosures> {
        if !self.holds(region) {
            return None;
        }
        self.base.derivative_enclosures(region)
    }

    /// That of the base over a region inside the box; none over one that reaches beyond it.
    fn exact_piece(&self, region: Box2) -> Option<(Patch, UpperBound)> {
        if !self.holds(region) {
            return None;
        }
        self.base.exact_piece(region)
    }

    /// In a periodic direction those of the base; in the others the ends of the region, the ends of the box within it
    /// and the boundaries of the base between them: beyond the box the surface is one span.
    ///
    /// # Cost
    /// The spans of the base over the places the surface takes ([`StraightSurface::clamped`]); allocations of both
    /// lists.
    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        let (us, vs) = self.base.spans(self.clamped(region));
        (self.spans_along(0, region, us), self.spans_along(1, region, vs))
    }

    /// Beyond the box ∞, in each direction in which (u, v) lies beyond, and where the box has no width; inside it the
    /// span of the base that holds the place, cut at the ends of the box; in a periodic direction that of the base at
    /// the nearest place of the box.
    ///
    /// # Cost
    /// The span widths of the base, and in a direction in which (u, v) lies inside the box the spans of the base along
    /// the box there, with an allocation.
    fn span_widths(&self, u: f64, v: f64) -> Vec2 {
        let (c, offsets) = self.nearest(u, v);
        let of_base = self.base.span_widths(c.x, c.y);
        let width = |k: usize| {
            if !self.straight[k] {
                return of_base.component(k);
            }
            let (lo, hi) = (self.over.min.component(k), self.over.max.component(k));
            let flat = compare_exact(lo, hi, "the ends of the box, apart where it has a width") == Ordering::Equal;
            if offsets[k].is_some() || flat {
                return f64::INFINITY;
            }
            let x = c.component(k);
            let (min, max) = (c.with_component(k, lo), c.with_component(k, hi));
            let (us, vs) = self.base.spans(Box2::new(min, max));
            let bounds = if k == 0 { us } else { vs };
            bounds
                .windows(2)
                .find(|w| {
                    compare_exact(w[0], x, "a place against the boundaries of the spans of the box")
                        != Ordering::Greater
                        && compare_exact(x, w[1], "a place against the boundaries of the spans of the box")
                            != Ordering::Greater
                })
                .map_or(f64::INFINITY, |w| w[1] - w[0])
        };
        Vec2::new(width(0), width(1))
    }

    /// The lines of the base along which the region takes it ([`StraightSurface::clamped`]) whose values lie in the
    /// region: its seams, and its joints, one order lower where the region reaches beyond the box along the line,
    /// since beyond it a derivative of the order k − 1 of the surface holds one of the order k of the base; a joint of
    /// the order 1 of the base stays one of the order 1. And the ends of the box in each direction in which it runs
    /// straight, joints of [`C1_JOINT_ORDER`]: the second derivatives jump there.
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        for line in self.base.singularities(self.clamped(region)) {
            let k = line.across();
            let held = compare_exact(
                region.min.component(k),
                line.at,
                "a line of the definition against the ends of a region or of the box, as given",
            ) != Ordering::Greater
                && compare_exact(
                    line.at,
                    region.max.component(k),
                    "a line of the definition against the ends of a region or of the box, as given",
                ) != Ordering::Greater;
            if !held {
                continue;
            }
            let along = line.axis.index();
            let beyond = self.straight[along]
                && (compare_exact(
                    region.min.component(along),
                    self.over.min.component(along),
                    "a line of the definition against the ends of a region or of the box, as given",
                ) == Ordering::Less
                    || compare_exact(
                        region.max.component(along),
                        self.over.max.component(along),
                        "a line of the definition against the ends of a region or of the box, as given",
                    ) == Ordering::Greater);
            let kind = match line.kind {
                SingularityKind::Joint(order) if beyond => SingularityKind::Joint(order.saturating_sub(1).max(1)),
                SingularityKind::Joint(_) | SingularityKind::Seam | SingularityKind::Pole => line.kind,
            };
            out.push(Singularity::new(line.axis, line.at, kind));
        }
        for (k, axis) in [(0, ParameterAxis::V), (1, ParameterAxis::U)] {
            if self.straight[k] {
                let ends = [self.over.min.component(k), self.over.max.component(k)];
                lines_in(
                    &mut out,
                    axis,
                    across(region, axis),
                    ends.map(|at| (at, SingularityKind::Joint(C1_JOINT_ORDER))),
                );
            }
        }
        canonical(out)
    }

    /// None: the base has none, and beyond the box every parameter line keeps the speed of the base at the rim.
    fn poles(&self) -> Vec<Singularity> {
        Vec::new()
    }

    /// The curve of the line on this surface, with its parameter.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        let (pu, pv) = self.periods();
        Some(match axis {
            ParameterAxis::U => self.line_on(Line2::new(Vec2::new(0.0, at), Vec2::new(1.0, 0.0)), pu),
            ParameterAxis::V => self.line_on(Line2::new(Vec2::new(at, 0.0), Vec2::new(0.0, 1.0)), pv),
        })
    }

    /// As on the base over a region inside the box; false over one that reaches beyond it, where the lines are not
    /// known to be lines of curvature.
    fn has_principal_parameter_lines(&self, region: Box2) -> bool {
        self.holds(region) && self.base.has_principal_parameter_lines(region)
    }

    /// Those of the base.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        self.base.parameters_are_lengths()
    }

    /// The straight continuation of the image of the base beside the box with its parameters multiplied by the factors
    /// of the base ([`SurfaceEval::parameter_factors`]): the nearest place of the box and the distances from it scale
    /// with the parameters, and each term of the formula is carried by the linear part of `t`.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        let base = self.base.similar(t)?;
        let k = self.base.parameter_factors(t);
        let scaled = |p: Vec2| Vec2::new(p.x * k.x, p.y * k.y);
        let over = Box2::new(scaled(self.over.min), scaled(self.over.max));
        StraightSurface::beside(base, over).map(|s| Surface::Straight(Arc::new(s)))
    }
}

/// A short description for developers, e.g. `straight beside [0.2, 0.8] × [0, 1] of sweep of line along line`.
impl fmt::Display for StraightSurface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (lo, hi) = (self.over.min, self.over.max);
        write!(
            f,
            "straight beside [{}, {}] × [{}, {}] of {}",
            lo.x, hi.x, lo.y, hi.y, self.base
        )
    }
}

#[cfg(test)]
mod tests;
