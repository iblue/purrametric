//! The extrusion: S(u, v) = P(u) + v·d, a profile curve moved along a unit direction.
//!
//! The profile is kept exactly, whatever its type, and algorithms on the extrusion become problems in the plane (the
//! intersection with a plane is the moved profile). The extrusion computes from its profile: derivatives by the chain
//! rule, boxes and cones from those of the profile, conservative where the profile's are; nothing is sampled.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, MODEL_EXTENT, Range, Transform, UpperBound, Vec2, Vec3, compare_exact,
};

use crate::analytic_box::{box3, plus3, sweep3};
use crate::approximation::HigherDerivativeBounds;
use crate::bernstein::Patch;
use crate::curve::Curve;
use crate::derivatives::{FOURTH_DERIVATIVES, NEXT_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{Domain, ParameterAxis, SurfaceSide};
use crate::eval::{CurveEval, DerivativeEnclosures, SurfaceEval, scale_grid};
use crate::knots::KnotVector;
use crate::line::Line;
use crate::normal_cone::NormalCone;
use crate::nurbs_surface::NurbsSurface;
use crate::periodic::single_span;
use crate::singularity::{Singularity, SingularityKind, across, canonical, lines_in, seams_in};
use crate::surface::Surface;

/// The surface the curve `profile` sweeps along the unit vector `direction`; u is the parameter of the profile, v the
/// arc length along `direction`. The normal is (P′ × d) / |P′ × d|.
///
/// Invariant: `direction` is a unit vector; P′ × d ≠ 0 everywhere in the domain of the profile, so the surface is
/// regular. Established by the caller of [`ExtrusionSurface::new`], which extrudes plane profiles along a direction
/// outside their plane.
///
/// # Cost
/// The size of the profile plus 24 bytes, on the heap behind the `Arc` of [`Surface::Extrusion`]. Every method costs
/// what the profile costs plus O(1).
#[derive(Clone, Debug, PartialEq)]
pub struct ExtrusionSurface {
    profile: Curve,
    direction: Vec3,
}

impl ExtrusionSurface {
    /// The box of the surface over `region` from `profile`, a box of its profile over the range of u: moved along the
    /// range of v.
    fn swept_box(&self, profile: Box3, region: Box2) -> Box3 {
        let ranges = std::array::from_fn(|k| Range::new(profile.min.component(k), profile.max.component(k)));
        box3(plus3(ranges, sweep3(self.direction, region.min.y, region.max.y)))
    }

    /// The extrusion of `profile` along `direction`.
    ///
    /// # Preconditions
    /// `direction` is a unit vector; P′ × `direction` ≠ 0 everywhere in the domain of the profile.
    pub fn new(profile: Curve, direction: Vec3) -> ExtrusionSurface {
        assert!(
            direction.is_unit(),
            "the direction of an extrusion is a unit vector, got {direction:?}"
        );
        ExtrusionSurface { profile, direction }
    }

    /// The exact patch over `region` where the profile is a NURBS curve and [u0, u1] lies within one of its pieces:
    /// the piece of the profile in Bernstein form (rational where the profile is) times the line of degree 1 in v,
    /// P(u) + v·d with the homogeneous coefficients wᵢ · (Pᵢ + v·d) at v0 and v1. Empty otherwise: a conic has no
    /// rational form in its parameter, the angle, and a range over several pieces no single polynomial.
    ///
    /// The exact case of the approximation of the surface ([`crate::Surface::approximate`]).
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane.
    ///
    /// # Returns
    /// The patch over `region`, exact up to rounding, or nothing.
    ///
    /// # Preconditions
    /// `region` lies in the domain, is bounded and has a width in both directions.
    ///
    /// # Cost
    /// One extraction of a knot interval of the profile, O(degree²), no allocation.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Curve, ExtrusionSurface, KnotVector, NurbsCurve, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    /// let points = vec![Vec3::ZERO, Vec3::new(1.0, 1.0, 0.0), Vec3::new(2.0, 0.0, 0.0)];
    /// let profile = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a parabola");
    /// let s = ExtrusionSurface::new(Curve::Nurbs(Arc::new(profile)), Vec3::Z);
    /// let patch = s.exact_patch(Box2::new(Vec2::new(0.25, -1.0), Vec2::new(0.75, 2.0))).expect("one piece");
    /// let (point, ..) = patch.derivatives_at(0.5, 1.0);
    /// assert!(point.dist(s.eval(0.5, 1.0)) < 1e-15);
    /// ```
    pub fn exact_patch(&self, region: Box2) -> Option<Patch> {
        let Curve::Nurbs(profile) = &self.profile else {
            return None;
        };
        let mut pieces = Vec::with_capacity(1);
        profile.pieces(region.min.x, region.max.x, |segment, shift| {
            let wide =
                compare_exact(segment.t0, segment.t1, "the ends of a piece as cut from the range") == Ordering::Less;
            if wide {
                pieces.push((*segment, shift));
            }
        });
        let [(segment, shift)] = pieces.as_slice() else {
            return None;
        };
        let mut patch = Patch::new(segment.degree, 1, region, segment.rational);
        for i in 0..=segment.degree {
            let w = segment.weights[i];
            let base = segment.points[i] + *shift * w;
            for (j, v) in [region.min.y, region.max.y].into_iter().enumerate() {
                let at = patch.index(i, j);
                patch.points[at] = base + self.direction * (v * w);
                patch.weights[at] = w;
            }
        }
        Some(patch)
    }

    /// The extrusion between the heights `v0` and `v1` as a NURBS surface with the same parameters, exact, where the
    /// profile is a NURBS curve without a winding: in u the knots, the control points and the weights of the profile
    /// (periodic where it is), in v degree 1 between two rows, the control points moved by v0 · d and v1 · d. Over the
    /// knots of the profile it is the extrusion up to the rounding of the sums; beyond them the extension
    /// of the NURBS surface, not that of the profile. Empty for a profile of another type (a conic has no polynomial
    /// form in its parameter, the angle), for one that winds, and where the surface is not regular.
    ///
    /// # Parameters
    /// - `v0`: the lower height, the start of the knots in v.
    /// - `v1`: the upper height.
    ///
    /// # Returns
    /// The NURBS surface over the knots of the profile × [v0, v1], or nothing.
    ///
    /// # Preconditions
    /// v0 < v1 by more than the parameter resolution, both finite.
    ///
    /// # Cost
    /// The control points copied twice and the check of the regularity of [`NurbsSurface::new`].
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Curve, ExtrusionSurface, KnotVector, NurbsCurve, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("clamped"));
    /// let points = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 0.0), Vec3::new(2.0, 0.0, 0.0)];
    /// let profile = NurbsCurve::new(knots, points, Vec::new()).expect("regular");
    /// let s = ExtrusionSurface::new(Curve::Nurbs(Arc::new(profile)), Vec3::Z);
    /// let nurbs = s.nurbs_between(-1.0, 3.0).expect("a NURBS profile");
    /// assert!(nurbs.eval(0.3, 2.5).dist(s.eval(0.3, 2.5)) < 1e-15);
    /// ```
    pub fn nurbs_between(&self, v0: f64, v1: f64) -> Option<NurbsSurface> {
        let Curve::Nurbs(profile) = &self.profile else {
            return None;
        };
        let still = compare_exact(
            profile.winding().length(),
            0.0,
            "the winding of a curve as stored: zero where it does not wind",
        ) == Ordering::Equal;
        if !still {
            return None;
        }
        let linear = KnotVector::new(1, vec![v0, v0, v1, v1], false)
            .unwrap_or_else(|e| panic!("heights v0 < v1 make a knot vector of degree 1, got {v0}, {v1}: {e:?}"));
        let points = profile
            .points()
            .iter()
            .flat_map(|&p| [p + self.direction * v0, p + self.direction * v1])
            .collect();
        let weights = profile.weights().iter().flat_map(|&w| [w, w]).collect();
        NurbsSurface::new(Arc::clone(profile.knots()), Arc::new(linear), points, weights).ok()
    }

    /// The profile, shared.
    pub fn profile(&self) -> &Curve {
        &self.profile
    }

    /// Whether the searches take the extrusion over `region` by Taylor patches ([`Surface::has_taylor_patches`]): as
    /// they take its profile over the range of u by Taylor pieces ([`Curve::has_taylor_pieces`]); the direction is a
    /// line.
    ///
    /// # Preconditions
    /// `region` is bounded.
    ///
    /// # Cost
    /// That of [`Curve::has_taylor_pieces`].
    pub(crate) fn has_taylor_patches(&self, region: Box2) -> bool {
        self.profile.has_taylor_pieces(region.min.x, region.max.x)
    }

    /// The unit direction.
    pub fn direction(&self) -> Vec3 {
        self.direction
    }

    /// The box `b` cut in u at the ends beyond which the profile is not evaluated ([`CurveEval::held_range`], e.g.
    /// the data of an intersection), the ends beyond which the surface is not ([`crate::Surface::held_at_ends`]); in
    /// v the surface goes on.
    ///
    /// # Cost
    /// O(1).
    pub fn held_at_ends(&self, b: Box2) -> Box2 {
        b.intersection(&ParameterAxis::U.held_band(self.profile.held_range()))
    }
}

impl SurfaceEval for ExtrusionSurface {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        self.profile.eval(u) + self.direction * v
    }

    /// ∂u^i S = P^(i)(u) for i ≥ 1, S_v = d; every mixed derivative and every higher one in v is zero. One call
    /// `profile.derivatives(u, order)`.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        let p = self.profile.derivatives(u, order);
        let mut d = SurfaceDerivatives::new(order);
        d.set(0, 0, p.at(0) + self.direction * v);
        for i in 1..=order {
            d.set(i, 0, p.at(i));
        }
        if order >= 1 {
            d.set(0, 1, self.direction);
        }
        d
    }

    /// Where the profile has its fourth derivative in closed form ([`Curve::has_fourth_derivative`]).
    fn has_fourth_derivatives(&self) -> bool {
        self.profile.has_fourth_derivative()
    }

    /// ∂u⁴ S = P⁗(u), every other one 0: S is linear in v. Empty where the profile has no fourth derivative in closed
    /// form ([`Curve::fourth_derivative`]).
    fn fourth_derivatives(&self, u: f64, _v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        let mut fourth = [Vec3::ZERO; FOURTH_DERIVATIVES];
        fourth[NEXT_DERIVATIVE_ORDER] = self.profile.fourth_derivative(u)?;
        Some(fourth)
    }

    fn normal(&self, u: f64, _v: f64) -> Vec3 {
        let tangent = self.profile.derivative(u);
        tangent
            .cross(self.direction)
            .normalized()
            .expect("an extrusion is regular: the tangent of its profile is never parallel to its direction")
    }

    /// (the period of the profile, empty).
    fn periods(&self) -> (Option<f64>, Option<f64>) {
        (self.profile.period(), None)
    }

    /// In u the domain of the profile with its reasons, in v unbounded. An empty request asks the profile nothing: it
    /// has no range in u to ask over.
    /// The range of the profile in u ([`Curve::defined_range`], a period from 0) times [`MODEL_EXTENT`] to both sides
    /// in v.
    fn defined_region(&self) -> Option<Box2> {
        let (u0, u1) = self.profile().defined_range(0.0);
        Some(Box2::new(Vec2::new(u0, -MODEL_EXTENT), Vec2::new(u1, MODEL_EXTENT)))
    }

    fn domain(&self, within: Box2) -> Domain {
        if within.is_empty() {
            return Domain::unlimited(Box2::empty());
        }
        let curve = self.profile.domain(within.min.x, within.max.x);
        let mut limits = [None; 4];
        limits[SurfaceSide::UMin.index()] = curve.start;
        limits[SurfaceSide::UMax.index()] = curve.end;
        let range = curve.range.map_or_else(Box2::empty, |u| {
            Box2::new(Vec2::new(u.lo(), within.min.y), Vec2::new(u.hi(), within.max.y))
        });
        Domain { range, limits }
    }

    /// The box of the profile over [u0, u1], swept along v·d for v in [v0, v1]: the Minkowski sum of the box with the
    /// segment from v0·d to v1·d, exact for the box of the profile.
    fn bounding_box(&self, region: Box2) -> Box3 {
        self.swept_box(self.profile.bounding_box(region.min.x, region.max.x), region)
    }

    fn tight_box(&self, region: Box2) -> Box3 {
        self.swept_box(self.profile.tight_box(region.min.x, region.max.x), region)
    }

    /// The extent of the profile over [u0, u1] along d ([`CurveEval::extent_along`]) plus that of the segment from
    /// v0·w to v1·w: d · S = d · P(u) + v (d · w), exact where that of the profile is.
    ///
    /// An extrusion side by side with another surface parts from it along its normal long before their
    /// boxes do, which the extent of the box does not show along a direction that is no axis (an oblique extrusion
    /// beside a loft that nearly follows it).
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        let (lo, hi) = self.profile.extent_along(region.min.x, region.max.x, d);
        Range::new(lo, hi)
            .plus(Range::spanning(region.min.y, region.max.y).scaled(self.direction.dot(d)))
            .ends()
    }

    /// The normal is P′ × d: it depends only on the part of P′ perpendicular to d, turned by 90° about d. So the
    /// tangent cone of the profile projected along d, its axis × d, with the same half angle.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        let c = self
            .profile
            .tangent_cone(region.min.x, region.max.x)
            .projected(self.direction);
        if c.is_all() {
            return NormalCone::all();
        }
        let axis = c
            .axis()
            .cross(self.direction)
            .normalized()
            .expect("the axis of a projected cone is perpendicular to the direction of the projection");
        NormalCone::new(axis, c.half_angle())
    }

    /// (the spans of the profile, one span in v).
    /// None: the surface is regular everywhere by its definition.
    fn poles(&self) -> Vec<Singularity> {
        Vec::new()
    }

    /// Those of the profile across u ([`Curve::joints`], [`Curve::period_start`]): its joins as joints, the seams of a
    /// closed profile; none in v, along which the surface is a line.
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        let span = across(region, ParameterAxis::V);
        lines_in(
            &mut out,
            ParameterAxis::V,
            span,
            self.profile
                .joints(span.0, span.1)
                .into_iter()
                .map(|(at, order)| (at, SingularityKind::Joint(order))),
        );
        if let Some(period) = self.profile.period() {
            seams_in(&mut out, ParameterAxis::V, span, self.profile.period_start(), period);
        }
        canonical(out)
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        (
            self.profile.spans(region.min.x, region.max.x),
            single_span(region.min.y, region.max.y),
        )
    }

    /// u: |S_u| = |P′(u)|, and |S_v| = 1.
    fn lengths_depend_on(&self) -> Option<ParameterAxis> {
        Some(ParameterAxis::U)
    }

    /// True if the profile over [u0, u1] runs perpendicular to the direction (a profile in a plane perpendicular to
    /// it, as an extrusion straight out of a sketch has): then F = P′ · d = 0, and M = 0 on every extrusion, its mixed
    /// derivative being zero. Checked at the points of the grid of [`SurfaceEval::parameter_scales`] over the spans of
    /// the profile: the unit tangent perpendicular to the direction within [`ANGULAR_RESOLUTION`], an angle (a unit
    /// lever). A profile in a plane runs perpendicular to the direction everywhere if it does at the points of a span,
    /// whose tangents span the plane, unless it is a line, whose one tangent is all there is.
    ///
    /// # Cost
    /// One evaluation of the first derivative of the profile per point of the grid; one allocation.
    fn has_principal_parameter_lines(&self, region: Box2) -> bool {
        let (us, _) = self.spans(region);
        scale_grid(&us).into_iter().all(|u| {
            self.profile
                .derivatives(u, 1)
                .at(1)
                .normalized()
                .is_some_and(|t| t.is_perpendicular_within(self.direction, 1.0, ANGULAR_RESOLUTION))
        })
    }

    /// The span of the profile in u, a single span in v.
    fn span_widths(&self, u: f64, _v: f64) -> Vec2 {
        let (s0, s1) = self.profile.span_at(u);
        Vec2::new(s1 - s0, f64::INFINITY)
    }

    /// Only the pure derivatives in u: ∂uⁱ S = P⁽ⁱ⁾(u) for i ≥ 2, and every derivative with ∂v is zero beyond S_v = d,
    /// which is constant ([`CurveEval::derivative_bounds_to_fourth`] of the profile). Empty where the profile has none.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        let [_, _, third, fourth] = self.profile.derivative_bounds_to_fourth(region.min.x, region.max.x)?;
        let zero = UpperBound::ZERO;
        Some(HigherDerivativeBounds {
            third: [zero, zero, zero, third],
            fourth: [zero, zero, zero, zero, fourth],
        })
    }

    /// ∂uⁱ S = P⁽ⁱ⁾(u) from the enclosures of the profile over the range of u ([`Curve::derivative_enclosures`]), S_v =
    /// d, every other 0. Empty where the profile has none, where a third derivative of it may jump among them.
    fn derivative_enclosures(&self, region: Box2) -> Option<DerivativeEnclosures> {
        let profile = self.profile.derivative_enclosures(region.min.x, region.max.x)?;
        let direction = Range::coordinates_of(self.direction);
        Some(DerivativeEnclosures::from_fn(|i, j| match (i, j) {
            (_, 0) => profile[i - 1],
            (0, 1) => direction,
            _ => [Range::point(0.0); 3],
        }))
    }

    /// (the bound of the profile over [u0, u1], 1): S_u = P′(u) and S_v = d, a unit vector. Empty where the profile
    /// has no bound.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let profile = self.profile.derivative_bound(region.min.x, region.max.x)?;
        Some(Vec2::new(profile, 1.0))
    }

    /// The profile moved by v along the direction, the line along the direction through the profile at u.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        Some(match axis {
            ParameterAxis::U => self
                .profile
                .transformed(&Transform::from_translation(self.direction * at)),
            ParameterAxis::V => Curve::Line(Line::new(self.profile.eval(at), self.direction)),
        })
    }

    /// The transformed profile along the transformed direction.
    /// u that of the profile, v the length along the direction.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        [self.profile.parameter_is_length(), true]
    }

    /// The profile's image, the unit direction turned.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        Some(Surface::Extrusion(std::sync::Arc::new(ExtrusionSurface::new(
            self.profile.similar(t)?,
            t.apply_direction(self.direction),
        ))))
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;
    use std::sync::Arc;

    use super::*;
    use crate::domain::DomainLimit;
    use crate::frame::Frame;
    use crate::test_support::*;
    use crate::{Ellipse, KnotVector, Line, NurbsCurve};

    fn extrusion() -> ExtrusionSurface {
        let frame = Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel");
        let direction = Vec3::new(0.3, 0.1, 1.0).normalized().expect("not zero");
        ExtrusionSurface::new(Curve::Ellipse(Ellipse::new(frame, 3.0, 1.2)), direction)
    }

    /// The enclosures of the partial derivatives hold them with their signs on the extrusion of an ellipse and of a
    /// cubic within one of its pieces, and shrink with the region; across the knot of the cubic, where its third
    /// derivative jumps, there are none.
    #[test]
    fn the_enclosures_of_an_extrusion_hold_its_derivatives_and_end_at_a_jump_of_the_third() {
        let e = extrusion();
        check_derivative_enclosures(&e, Box2::new(Vec2::new(0.5, -1.0), Vec2::new(1.4, 2.0)), 4);
        check_enclosures_shrink(&e, Box2::new(Vec2::new(0.5, -1.0), Vec2::new(1.4, 2.0)), 4);
        let cubic = ExtrusionSurface::new(
            Curve::Nurbs(Arc::new(crate::approximation_tests::cubic_profile())),
            Vec3::new(0.0, 0.6, 0.8),
        );
        check_enclosures_shrink(&cubic, Box2::new(Vec2::new(0.05, -1.0), Vec2::new(0.45, 1.0)), 4);
        assert_eq!(
            cubic.derivative_enclosures(Box2::new(Vec2::new(0.4, 0.0), Vec2::new(0.6, 1.0))),
            None
        );
    }

    #[test]
    fn the_extrusion_of_a_nurbs_profile_is_a_nurbs_surface_and_of_a_conic_none() {
        let profile = Arc::new(crate::approximation_tests::cubic_profile());
        let direction = Vec3::new(0.0, 0.6, 0.8);
        let cubic = ExtrusionSurface::new(Curve::Nurbs(Arc::clone(&profile)), direction);
        let nurbs = cubic.nurbs_between(-1.5, 2.0).expect("a NURBS profile");
        assert!(
            Arc::ptr_eq(nurbs.u_knots(), profile.knots()),
            "the knots of the profile"
        );
        let range = nurbs.knot_range();
        let (u0, u1) = profile.knots().range();
        assert_eq!(
            (range.min.x, range.max.x, range.min.y, range.max.y),
            (u0, u1, -1.5, 2.0)
        );
        for i in 0..=10 {
            for v in [-1.5, 0.3, 2.0] {
                let u = u0 + (u1 - u0) * f64::from(i) / 10.0;
                assert!(nurbs.eval(u, v).dist(cubic.eval(u, v)) < 1e-14, "at ({u}, {v})");
                assert!(
                    nurbs.normal(u, v).dist(cubic.normal(u, v)) < 1e-12,
                    "the normal at ({u}, {v})"
                );
            }
        }
        assert!(
            extrusion().nurbs_between(-1.0, 1.0).is_none(),
            "an ellipse has no such form"
        );
    }

    #[test]
    fn derivatives_match_differences() {
        check_surface_derivatives(&extrusion(), 0.8, -0.4);
        check_surface_derivatives(&extrusion(), 4.0, 2.0);
    }

    #[test]
    fn the_fourth_derivatives_are_those_of_the_profile_along_u_and_none_on_a_profile_without() {
        check_fourth_derivatives(&extrusion(), 0.8, -0.4);
        let cubic = ExtrusionSurface::new(
            Curve::Nurbs(Arc::new(crate::approximation_tests::cubic_profile())),
            Vec3::new(0.0, 0.6, 0.8),
        );
        let (u0, u1) = cubic.profile().defined_range(0.0);
        check_fourth_derivatives(&cubic, u0 + 0.3 * (u1 - u0), 1.0);
        // A curve on an offset has no fourth derivative in closed form, so neither has the surface extruded from it.
        let on_offset = crate::SurfaceCurve::new(
            offset_cylinder(),
            crate::PCurve::Line2(crate::Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
        );
        let lifted = ExtrusionSurface::new(Curve::Surface(Arc::new(on_offset)), Vec3::Z);
        assert!(lifted.fourth_derivatives(0.5, 0.5).is_none());
    }

    #[test]
    fn box_and_cone_contain_the_region() {
        for (u0, u1) in [(0.2, 1.3), (-1.0, 0.5), (0.0, TAU)] {
            check_surface_bounds(&extrusion(), Box2::new(Vec2::new(u0, -1.0), Vec2::new(u1, 2.0)));
        }
    }

    #[test]
    fn the_extent_along_the_normal_of_an_oblique_extrusion_is_that_of_its_profile() {
        // A quarter of the circle of radius 2 about z in z = 0, extruded along (0, 1, 1) / √2: along the normal at its
        // middle the profile bulges by its sagitta 2 · (1 − cos(π/4)) only, while the box of the piece reaches along
        // that normal over the chord and the oblique sweep.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let direction = Vec3::new(0.0, 1.0, 1.0).normalized().expect("not zero");
        let s = ExtrusionSurface::new(Curve::Circle(crate::Circle::new(frame, 2.0)), direction);
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(std::f64::consts::FRAC_PI_2, 3.0));
        let middle = region.center();
        let n = s.normal(middle.x, middle.y);
        let (lo, hi) = s.extent_along(region, n);
        let (box_lo, box_hi) = s.bounding_box(region).extent_along(n);
        let sagitta = 2.0 * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
        assert!(hi - lo < 1.5 * sagitta, "[{lo}, {hi}] against the sagitta {sagitta}");
        assert!(
            box_hi - box_lo > 2.0 * (hi - lo),
            "[{box_lo}, {box_hi}] against [{lo}, {hi}]"
        );
        check_surface_bounds(&s, region);
    }

    #[test]
    fn transformed_keeps_the_parametrization() {
        check_surface_transform(&extrusion(), &motion(), 0.4, -1.2);
        check_surface_transform(&extrusion(), &reflection(), 2.0, 0.3);
    }

    #[test]
    fn periods_and_domain_follow_the_profile() {
        assert_eq!(extrusion().periods(), (Some(TAU), None));
        let line = ExtrusionSurface::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), Vec3::Z);
        assert_eq!(line.periods(), (None, None));
        let within = Box2::new(Vec2::new(-1.0, f64::NEG_INFINITY), Vec2::new(1.0, f64::INFINITY));
        assert_eq!(line.domain(within), Domain::unlimited(within));
        assert_eq!(line.normal(0.3, 2.0), -Vec3::Y);
    }

    #[test]
    fn a_request_beyond_the_end_of_the_profile_is_empty_with_its_limit() {
        // A cubic that brakes hard at its end folds in its extension.
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("one span");
        let points = vec![Vec3::ZERO, Vec3::X, Vec3::X * 2.0, Vec3::X * 2.1];
        let profile = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular in its range");
        let e = ExtrusionSurface::new(Curve::Nurbs(Arc::new(profile)), Vec3::Z);
        let d = e.domain(Box2::new(Vec2::new(5.0, 0.0), Vec2::new(6.0, 1.0)));
        assert!(d.range.is_empty());
        assert_eq!(d.limit(SurfaceSide::UMax), Some(DomainLimit::Folds));
    }

    #[test]
    fn the_derivative_bounds_are_those_of_the_profile_and_one() {
        let e = extrusion();
        let region = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(TAU, 2.0));
        let b = check_surface_derivative_bounds(&e, region, Vec2::new(exact_bound(), exact_bound()));
        assert_eq!(b, Vec2::new(3.0, 1.0));
        let near_vertex = Box2::new(Vec2::new(-0.2, 0.0), Vec2::new(0.3, 1.0));
        let b = check_surface_derivative_bounds(&e, near_vertex, Vec2::new(exact_bound(), exact_bound()));
        assert_eq!(Some(b.x), e.profile().derivative_bound(-0.2, 0.3));
    }
}
