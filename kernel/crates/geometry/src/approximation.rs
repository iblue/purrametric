//! The polynomial approximation of a surface over a region of its parameter plane: one patch in Bernstein form with
//! the same parametrization as the surface, and certified bounds of its deviation in position, in the first
//! derivatives and in the direction of the normal ([`Approximation`]). For the intersection of two surfaces by
//! subdivision, which works on the control points of polynomial patches (boxes, cones of normals) and widens what it
//! derives from them by the bounds, so that what it excludes is excluded for the exact surfaces too.
//!
//! **Construction.** A NURBS surface over a region within one of its pieces is that piece, cut to the region, exact
//! ([`crate::NurbsSurface`]); an extrusion of a NURBS curve within one piece of it likewise. Every other surface with
//! bounds of its higher derivatives ([`SurfaceEval::higher_derivative_bounds`]) gets the Taylor polynomial of degree
//! n − 1 about the middle of the region, n = 4 with finite bounds on the fourth derivatives and n = 3
//! otherwise, as a bicubic patch ([`taylor_patch`]). The patches of neighbouring regions do not join; the subdivision
//! uses each one alone.
//!
//! **Certificate.** Along the segment from the middle c to a point p of the region, g(τ) = S(c + τ(p − c)) has the
//! derivatives of the Taylor polynomial T at τ = 0 up to the order n − 1, so by the remainder of Lagrange (in its
//! integral form, which needs g⁽ⁿ⁻¹⁾ only absolutely continuous) |S(p) − T(p)| ≤ sup |g⁽ⁿ⁾| / n! ≤ Σᵢ Mᵢ · aⁱ · bⁿ⁻ⁱ /
//! (i! (n − i)!), with a, b the half widths of the region and Mᵢ the bound of |∂uⁱ ∂vⁿ⁻ⁱ S|. The derivative ∂u T is the
//! Taylor polynomial of S_u of degree n − 2, so the same argument one order lower bounds |S_u − T_u| with the bounds
//! of ∂u S of the order n − 1, and likewise for S_v. The normals: with |S_u − T_u| ≤ δ_u and |S_v − T_v| ≤ δ_v, S_u ×
//! S_v − T_u × T_v = (S_u − T_u) × S_v + T_u × (S_v − T_v) is at most δ_u (|T_v| + δ_v) + |T_u| δ_v = Δ, and a vector
//! within Δ of one of length at least N > Δ deviates from its direction by at most arcsin(Δ / N). |T_u| and |T_v| are
//! bounded by the hulls of the coefficients of the derivatives of the patch, and |T_u × T_v| from below by its value
//! at the middle less the largest change the hulls allow ([`normal_bounds`]); |S_u × S_v| from below by that less Δ.
//! The second derivatives of S over the region are those at the middle plus the bounds of the third ones times the
//! half widths, for the curvature of an intersection curve.
//!
//! Rounding: every bound is computed with its operations rounded outward ([`UpperBound`], [`LowerBound`], ranges of
//! [`pm_numerics::Range`]): the half widths about the middle as computed, the remainders, Δ and δ_u, δ_v up, N down,
//! the arcsine of Δ / N up by the error bound of the arctangent; the bounds of the higher derivatives the types give
//! are rounded up by the types themselves ([`HigherDerivativeBounds`]). The Taylor coefficients enter the Bernstein form
//! on ranges, and the patch strays from the polynomial of the coefficients by at most the distance of its points from
//! their ranges, which δ, δ_u and δ_v carry ([`bernstein_of`]). So a bound holds for the quantities as the formula
//! names them, not only in exact arithmetic; at a pole, where N loses its digits by cancellation, it says nothing
//! rather than something wrong. Not added: the error of the evaluation of the derivatives at the middle, which belongs
//! to the evaluator of each type (some units in the last place of the derivatives, times the powers of the half widths
//! with which a coefficient enters), and the rounding of the extraction of the pieces of a NURBS from its control
//! points, of which the exact pieces and the bounds of their derivatives hold the pieces as extracted.

use std::cmp::Ordering;

use pm_numerics::{
    Box2, Box3, LowerBound, OrientedBox, Range, UpperBound, Vec2, Vec3, binomial, compare_exact, cross_of_ranges,
    is_sliver, larger_exact, power_to_bernstein, same_parameter,
};

use crate::bernstein::{KeptPatch, Patch, Segment};
use crate::derivatives::SurfaceDerivatives;
use crate::domain::ParameterAxis;
use crate::eval::{CurveEval, SurfaceEval};
use crate::normal_cone::NormalCone;
use crate::singularity::{Singularity, SingularityKind};

/// The degree of a Taylor patch in each direction: cubic, which holds the Taylor polynomial of degree 3 in two
/// variables (total degree 3, so at most 3 in each). Follows from the order of the certificate.
pub(crate) const TAYLOR_DEGREE: usize = 3;

/// The factorials 0! … 4!, for the coefficients of the Taylor polynomials and their remainders. Follow from the
/// mathematics.
pub(crate) const FACTORIALS: [f64; 5] = [1.0, 1.0, 2.0, 6.0, 24.0];

/// Bounds of the partial derivatives of the third and the fourth order of a surface over a region: `third[i]` bounds
/// |∂uⁱ ∂v³⁻ⁱ S|, `fourth[i]` bounds |∂uⁱ ∂v⁴⁻ⁱ S|.
///
/// Invariant: every entry bounds its derivative of the exact surface over the region after the rounding of its
/// computation ([`UpperBound`], which is not negative by its own invariant). A third derivative bound holds wherever
/// the third derivative exists, so it is a Lipschitz constant of the second derivatives, which are continuous on every
/// surface. The fourth ones hold where the third derivatives are continuous over the region and are ∞ where one may
/// jump within it (a knot of a NURBS, a node of a loft, the join of two pieces of a fit). Established by the types
/// that compute them, each operation rounded up.
///
/// # Cost
/// 72 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HigherDerivativeBounds {
    /// |∂uⁱ ∂v³⁻ⁱ S| ≤ `third[i]`.
    pub third: [UpperBound; 4],
    /// |∂uⁱ ∂v⁴⁻ⁱ S| ≤ `fourth[i]`, ∞ where a third derivative may jump.
    pub fourth: [UpperBound; 5],
}

impl HigherDerivativeBounds {
    /// The bounds a Taylor polynomial of the surface takes its remainder from ([`finite_order`]): the fourth ones where
    /// all are finite (degree 3), else the third ones where all are (degree 2); empty where neither.
    pub fn remainder_order(&self) -> Option<&[UpperBound]> {
        finite_order(&self.fourth, &self.third)
    }
}

/// Certified bounds of the deviation of an approximation F from its surface S over a region, at equal parameters.
///
/// Invariant: every entry bounds its deviation after the rounding of its computation ([`UpperBound`]); the angle lies
/// in [0, π], a little above π where no bound can be given. Established by [`crate::Surface::approximate`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DeviationBounds {
    /// |S − F| ≤ `position`, in mm.
    pub position: UpperBound,
    /// |S_u − F_u| ≤ `u_derivative`, in mm per unit of u.
    pub u_derivative: UpperBound,
    /// |S_v − F_v| ≤ `v_derivative`, in mm per unit of v.
    pub v_derivative: UpperBound,
    /// The angle between the normals S_u × S_v and F_u × F_v is at most `normal_angle`, in radians.
    pub normal_angle: UpperBound,
}

impl DeviationBounds {
    /// No deviation: the approximation is the surface.
    pub const EXACT: DeviationBounds = DeviationBounds {
        position: UpperBound::ZERO,
        u_derivative: UpperBound::ZERO,
        v_derivative: UpperBound::ZERO,
        normal_angle: UpperBound::ZERO,
    };
}

/// A polynomial patch over a region of a surface with the same parametrization, the certified bounds of its
/// deviation from the surface over that region, and certified bounds of the exact surface over it that the patch
/// gives: of its second derivatives and, from below, of the length of its normal S_u × S_v. The last two bound the
/// curvature of an intersection curve over the region.
///
/// Invariant: the region of `patch` is the region asked; every bound holds over it, ∞ (second derivatives) or 0
/// (normal) where none can be given. Established by [`crate::Surface::approximate`].
///
/// # Cost
/// A [`Patch`] on the stack, about 4.6 KB.
#[derive(Clone, Copy, Debug)]
pub struct Approximation {
    /// The patch, in Bernstein form over the region; rational only where an exact conversion needs it.
    pub patch: Patch,
    /// The bounds of its deviation from the surface over the region.
    pub deviation: DeviationBounds,
    /// Bounds of |S_uu|, |S_uv| and |S_vv| of the exact surface over the region; ∞ for an exact rational patch.
    pub second_derivatives: [f64; 3],
    /// A lower bound of |S_u × S_v| of the exact surface over the region; 0 where none is proven.
    pub least_normal: f64,
    /// A cone that surely holds the normals of the exact surface over the region: that of the coefficients of the
    /// normal of the patch ([`Patch::normal_coefficients`]) widened by the angle of the deviation of the normals; for
    /// an exact piece the cone of the surface over the region, which knows its poles (where the normal of the piece
    /// vanishes on a side and its factor is divided out). Every direction where none can be given.
    pub normal_cone: NormalCone,
}

/// An [`Approximation`] as it is kept in number, by a surface for the pieces it was asked for and by the searches for
/// their nodes, which share it: its patch without the places its degrees leave unused, and the enclosures of the patch
/// every search asks for first.
///
/// Invariant: `space`, `oriented` and `derivatives` are those of the patch ([`Patch::hull`], [`Patch::oriented_box`],
/// [`Patch::derivative_bounds`]). Established by [`Approximation::kept`].
///
/// # Cost
/// About 400 bytes and the places of the patch on the heap: 384 bytes for a bicubic one.
#[derive(Clone, Debug)]
pub struct KeptApproximation {
    patch: KeptPatch,
    deviation: DeviationBounds,
    second_derivatives: [f64; 3],
    least_normal: f64,
    normal_cone: NormalCone,
    space: Box3,
    oriented: OrientedBox,
    derivatives: Vec2,
}

impl KeptApproximation {
    /// The approximation, on the stack again.
    ///
    /// # Cost
    /// A copy of the places and the filling of the rest of a [`Patch`], about 4.6 KB.
    pub fn approximation(&self) -> Approximation {
        Approximation {
            patch: self.patch.patch(),
            deviation: self.deviation,
            second_derivatives: self.second_derivatives,
            least_normal: self.least_normal,
            normal_cone: self.normal_cone,
        }
    }

    /// The region of the patch.
    pub fn region(&self) -> Box2 {
        self.patch.region()
    }

    /// The number of control points of the patch.
    pub(crate) fn places(&self) -> usize {
        self.patch.places()
    }

    /// The bounds of the deviation of the patch from the surface ([`Approximation::deviation`]).
    pub fn deviation(&self) -> DeviationBounds {
        self.deviation
    }

    /// The cone of the normals of the exact surface ([`Approximation::normal_cone`]).
    pub fn normal_cone(&self) -> NormalCone {
        self.normal_cone
    }

    /// The box of the control points of the patch, which holds the patch, not the surface.
    pub fn patch_box(&self) -> Box3 {
        self.space
    }

    /// The oriented box of the patch ([`Patch::oriented_box`]).
    pub fn oriented_box(&self) -> OrientedBox {
        self.oriented
    }

    /// Bounds of the first derivatives of the patch ([`Patch::derivative_bounds`]).
    pub fn derivative_bounds(&self) -> Vec2 {
        self.derivatives
    }

    /// The range of the patch along `d` ([`Patch::extent_along`]).
    ///
    /// # Cost
    /// One dot product per control point, no allocation.
    pub fn extent_along(&self, d: Vec3) -> Range {
        self.patch.extent_along(d)
    }
}

impl Approximation {
    /// The approximation as it is kept in number.
    ///
    /// # Cost
    /// The enclosures of the patch, O(1) arithmetic per control point, and an allocation, two for a rational patch.
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// # use pm_geometry::{KnotVector, NurbsSurface, Surface};
    /// # use pm_numerics::{Box2, Vec2, Vec3};
    /// # let k = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).unwrap());
    /// # let points = vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::X + Vec3::Y];
    /// # let surface = Surface::Nurbs(Arc::new(NurbsSurface::new(k.clone(), k, points, vec![]).unwrap()));
    /// let approximation = surface.approximate(Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))).unwrap();
    /// let kept = approximation.kept();
    /// assert_eq!(kept.patch_box().max, Vec3::X + Vec3::Y);
    /// assert_eq!(kept.approximation().patch.value(0.5, 0.5), approximation.patch.value(0.5, 0.5));
    /// ```
    pub fn kept(&self) -> KeptApproximation {
        KeptApproximation {
            patch: self.patch.kept(),
            deviation: self.deviation,
            second_derivatives: self.second_derivatives,
            least_normal: self.least_normal,
            normal_cone: self.normal_cone,
            space: Box3::from_points(self.patch.hull()),
            oriented: self.patch.oriented_box(),
            derivatives: self.patch.derivative_bounds(),
        }
    }

    /// The approximation over `part` ⊆ the region of the patch that this one gives without a new construction: the
    /// patch cut to `part` ([`Patch::subdivided`]), with the same bounds of the deviation, of the second derivatives
    /// and of the least normal, which hold over every part of the region they were proven for; and as the cone of the
    /// normals the narrower of this cone and that of the coefficients of the normal of the cut patch widened by the
    /// angle of the deviation of the normals, both of which hold every normal of the surface over `part`. The deviation
    /// does not fall with the part; whoever needs that asks [`crate::Surface::approximate`] over it.
    ///
    /// # Preconditions
    /// `part` lies in the region of the patch and has a width in both directions.
    ///
    /// # Cost
    /// De Casteljau on the coefficients in both directions and the cone of the coefficients of the normal of the cut
    /// patch: O(degree⁴) arithmetic, no allocation.
    pub fn restricted(&self, part: Box2) -> Approximation {
        let region = self.patch.region();
        assert!(
            region.contains(part.min) && region.contains(part.max),
            "a part of an approximation lies in its region, got {part:?} in {region:?}"
        );
        let patch = self.patch.subdivided(part);
        let own = patch.normal_coefficients([false; 4]).cone();
        let normal_cone = if own.is_all() {
            self.normal_cone
        } else {
            let widened = NormalCone::new(own.axis(), widened_angle(own.half_angle(), self.deviation.normal_angle));
            match compare_exact(
                widened.half_angle(),
                self.normal_cone.half_angle(),
                "half angles of two cones that both hold every normal, the narrower of which is kept; on a tie the \
                 cut one",
            ) {
                Ordering::Less | Ordering::Equal => widened,
                Ordering::Greater => self.normal_cone,
            }
        };
        Approximation {
            patch,
            normal_cone,
            ..*self
        }
    }
}

/// Σᵢ `bounds[i]` · aⁱ · bᵏ⁻ⁱ / (i! (k − i)!) for k = bounds.len() − 1, rounded up: the remainder of Lagrange of a
/// Taylor polynomial of degree k − 1 over a rectangle of the half widths a and b, with `bounds[i]` the bound of
/// |∂uⁱ ∂vᵏ⁻ⁱ| of the function. A half width 0 leaves out the terms it enters, also with a bound of ∞.
///
/// # Preconditions
/// The bounds cover every partial of one order k from 1 through 4 in increasing order of the number of u derivatives.
pub(crate) fn remainder(bounds: &[UpperBound], a: UpperBound, b: UpperBound) -> UpperBound {
    let k = bounds.len() - 1;
    (0..=k)
        .map(|i| (bounds[i] * (a.power(i) * b.power(k - i))).over(LowerBound::new(FACTORIALS[i] * FACTORIALS[k - i])))
        .sum()
}

/// The half widths of `region` about its middle as computed, rounded up: the reach of the Taylor polynomial about it.
pub(crate) fn half_widths(region: Box2, middle: Vec2) -> (UpperBound, UpperBound) {
    (
        Range::new(region.min.x, region.max.x).reach_from(middle.x),
        Range::new(region.min.y, region.max.y).reach_from(middle.y),
    )
}

/// The half angle `half` of a cone widened by `angle`, rounded up: the cone that holds every direction within `angle`
/// of one in the cone.
pub(crate) fn widened_angle(half: f64, angle: UpperBound) -> f64 {
    (UpperBound::new(half) + angle).value()
}

/// The bicubic patch in Bernstein form over `region` of the Taylor polynomial Σ dᵢⱼ / (i! j!) · duⁱ · dvʲ about `middle`
/// (du = u − u_m, dv = v − v_m) with the derivatives dᵢⱼ = `d[i][j]`, of degree at most 3 in each variable, and a bound
/// of how far the patch strays from that polynomial after the rounding. With s, t ∈ [0, 1] across the region, du = α +
/// β s for α = u_min − u_m and the width β; (α + β s)ⁱ = Σₘ C(i, m) αⁱ⁻ᵐ βᵐ sᵐ and sᵐ = Σₖ C(k, m) / C(3, m) · B₃ₖ(s),
/// so the Bernstein coefficient (k, l) is Σᵢⱼ dᵢⱼ Uᵢₖ Vⱼₗ with Uᵢₖ = Σₘ C(i, m) αⁱ⁻ᵐ βᵐ C(k, m) / (C(3, m) i!) along u and
/// V alike along v: separable, first Tᵢₗ = Σⱼ dᵢⱼ Vⱼₗ, then Σᵢ Uᵢₖ Tᵢₗ. Each elementary term passes through at most
/// [`TAYLOR_ROUNDINGS`] roundings, so a coordinate of a coefficient errs by at most that many units u = 2⁻⁵³ times the
/// sum of the magnitudes of its terms (Higham's γₙ), which the same passes on magnitudes give. The patch lies within the
/// largest such error of the polynomial everywhere (the Bernstein basis is a partition of unity), and its derivatives
/// along u within 2 · 3 / β of that (the coefficients of the derivative are 3 / β times the differences of neighbours),
/// along v alike. The offsets α are taken from the middle as given, the point the coefficients belong to, not as the
/// half width about the centre of the region.
///
/// # Returns
/// The patch and the bounds of its distance from the polynomial in position, along u and along v.
///
/// # Cost
/// Some 400 operations; no allocation.
fn bernstein_of(d: &[[Vec3; 4]; 4], region: Box2, middle: Vec2) -> (Patch, [UpperBound; 3]) {
    let widths = [region.max.x - region.min.x, region.max.y - region.min.y];
    let offsets = [region.min.x - middle.x, region.min.y - middle.y];
    let (u, u_size) = expansion_weights(offsets[0], widths[0]);
    let (v, v_size) = expansion_weights(offsets[1], widths[1]);
    let (mut along, mut along_size) = ([[Vec3::ZERO; 4]; 4], [[0.0; 4]; 4]);
    for i in 0..=TAYLOR_DEGREE {
        for l in 0..=TAYLOR_DEGREE {
            for j in 0..=TAYLOR_DEGREE - i {
                along[i][l] = along[i][l] + d[i][j] * v[j][l];
                along_size[i][l] += largest_coordinate(d[i][j]) * v_size[j][l];
            }
        }
    }
    let mut patch = Patch::new(TAYLOR_DEGREE, TAYLOR_DEGREE, region, false);
    let mut largest: f64 = 0.0;
    for k in 0..=TAYLOR_DEGREE {
        for l in 0..=TAYLOR_DEGREE {
            let (mut point, mut size) = (Vec3::ZERO, 0.0);
            for i in 0..=TAYLOR_DEGREE {
                point = point + along[i][l] * u[i][k];
                size += along_size[i][l] * u_size[i][k];
            }
            let at = patch.index(k, l);
            patch.points[at] = point;
            largest = larger_exact(
                largest,
                size,
                "sums of magnitudes, the largest of which bounds all; a tie changes nothing",
            );
        }
    }
    // Per coordinate within the count times the sum of magnitudes; a point within √3 times that.
    let unit = UpperBound::new(f64::EPSILON / 2.0);
    let per_coordinate =
        UpperBound::new(largest) * (UpperBound::new(TAYLOR_ROUNDINGS) * unit) + UpperBound::new(UNDERFLOW);
    let stray = per_coordinate * UpperBound::new(3.0).root();
    // The coefficients of a derivative: 3 / β times differences of two coefficients, each within `stray`; β as computed
    // within a unit of the exact width.
    let derivative = |beta: f64| {
        let exact_width = LowerBound::new(beta).minus(UpperBound::new(beta * f64::EPSILON));
        (UpperBound::new(2.0 * TAYLOR_DEGREE as f64) * stray).over(exact_width)
    };
    (patch, [stray, derivative(widths[0]), derivative(widths[1])])
}

/// The weights Uᵢₖ of [`bernstein_of`] along one direction, the factorial of i folded in, with the sums of the
/// magnitudes of their summands: Uᵢₖ = Σₘ C(i, m) αⁱ⁻ᵐ βᵐ C(k, m) / (C(3, m) i!) over m ≤ min(i, k).
fn expansion_weights(alpha: f64, beta: f64) -> ([[f64; 4]; 4], [[f64; 4]; 4]) {
    let power = |x: f64, n: usize| (0..n).fold(1.0, |p, _| p * x);
    let (mut w, mut magnitude) = ([[0.0; 4]; 4], [[0.0; 4]; 4]);
    for i in 0..=TAYLOR_DEGREE {
        for k in 0..=TAYLOR_DEGREE {
            for m in 0..=i.min(k) {
                let ratio = binomial(k, m) / binomial(TAYLOR_DEGREE, m);
                let term = binomial(i, m) * power(alpha, i - m) * power(beta, m) * ratio;
                w[i][k] += term;
                magnitude[i][k] += term.abs();
            }
            w[i][k] /= FACTORIALS[i];
            magnitude[i][k] /= FACTORIALS[i];
        }
    }
    (w, magnitude)
}

/// The largest magnitude of a coordinate of `p`.
fn largest_coordinate(p: Vec3) -> f64 {
    larger_exact(
        larger_exact(p.x.abs(), p.y.abs(), "magnitudes of coordinates; a tie changes nothing"),
        p.z.abs(),
        "magnitudes of coordinates; a tie changes nothing",
    )
}

/// The roundings an elementary term dᵢⱼ Uᵢₖ Vⱼₗ of [`bernstein_of`] passes through at most, counted at its formula with
/// the powers up to the third: α and β each rounded once and raised by up to two products (2p − 1 ≤ 5 for each power),
/// the product of the binomial with both powers and the ratio of binomials (four), the sum of up to four summands
/// (three) and the division by i! (one), so 18 for U and 18 for V; the product with dᵢⱼ and the sum of up to four terms
/// for T (four), the product with U and the sum of up to four terms for the coefficient (four): 44. Rounded up to 48
/// for the rounding of the sum of the magnitudes itself, which is computed alike, and the second order of γₙ = nu /
/// (1 − nu).
const TAYLOR_ROUNDINGS: f64 = 48.0;

/// An absolute bound of what the subnormal numbers add to the errors of a sum of products counted at its formula
/// ([`bernstein_of`], [`crate::pieces::Pieces::bezier_ranges`]): a product below 2⁻¹⁰²² loses its relative accuracy,
/// by at most half the least subnormal number; a thousand such roundings in the terms of one result (2⁻¹⁰), each
/// 2⁻¹⁰⁷⁵, stay below 2⁻¹⁰⁶⁴ = 2⁻¹⁰²² · 2⁻⁵² · 2¹⁰. Follows from the format.
pub(crate) const UNDERFLOW: f64 = f64::MIN_POSITIVE * f64::EPSILON * 1024.0 / 2.0;

/// The cone of the normals of the surface over `region`, one side of which lies on the pole `line`, from its second
/// order (the first step of the local procedure at a pole): with the pole along u at v = v₀ (the u line contracts, so
/// S_u(u, v₀) = 0), S_u(u, v) = ∫ S_uv(u, t) dt from v₀ to v = (v − v₀) · G, G a mean of S_uv along the segment, so in
/// the ball of radius r_G about S_uv at the middle that holds S_uv over the region (r_G = |S_uuv| · a + |S_uvv| · b by
/// the mean value theorem, a and b the half widths). The normal S_u × S_v = (v − v₀) · (G × S_v) has, on the side of
/// the pole where the region lies, the direction of ±G × S_v, with S_v in the ball of radius r_V = |S_uv| · a +
/// |S_vv| · b about S_v at the middle. With w = S_uv × S_v at the middle, Δ = r_G (|S_v| + r_V) + |S_uv| · r_V bounds
/// |G × S_v − w|, and every normal lies within arcsin(Δ / |w|) of ±w/|w| where |w| > Δ; none where the lower bound of
/// |G × S_v| does not exclude zero (no cone rather than a wrong one). The pole along v at u = u₀ likewise with
/// S_v = (u − u₀) · G and the normal (u − u₀) · (S_u × G). So the cone of a node at a pole, a smooth pole or an apex
/// alike, is tested like any other. Every quantity rounded outward as in [`normal_bounds`].
///
/// # Parameters
/// - `middle`: the derivatives of the surface at the middle of `region`, up to the second order at least.
/// - `third`: bounds of the third derivatives over `region` ([`HigherDerivativeBounds::third`]).
/// - `second`: bounds of |S_uu|, |S_uv|, |S_vv| over `region` ([`second_derivative_bounds`]).
/// - `region`: the range of parameters the cone holds the normals of, one side of it on the pole.
/// - `line`: a singular line of the surface; none unless it is a pole on a side of `region`.
///
/// # Cost
/// O(1).
fn pole_cone(
    middle: &SurfaceDerivatives,
    third: [UpperBound; 4],
    second: [f64; 3],
    region: Box2,
    line: Singularity,
) -> Option<NormalCone> {
    let k = line.across();
    let (lo, hi) = (region.min.component(k), region.max.component(k));
    // The side of the region on the pole: its parameters as given within the parameter resolution of the line.
    let sign = if same_parameter(lo, line.at) {
        1.0
    } else if same_parameter(hi, line.at) {
        -1.0
    } else {
        return None;
    };
    let (a, b) = half_widths(region, region.center());
    let up = UpperBound::new;
    let r_g = third[2] * a + third[1] * b;
    let (other, r_other) = match line.axis {
        ParameterAxis::U => (middle.at(0, 1), up(second[1]) * a + up(second[2]) * b),
        ParameterAxis::V => (middle.at(1, 0), up(second[0]) * a + up(second[1]) * b),
    };
    let g = middle.at(1, 1);
    let (g_range, other_range) = (Range::coordinates_of(g), Range::coordinates_of(other));
    // w = G × S_v for a pole along u, S_u × G for one along v: the order of the factors of S_u × S_v.
    let w = match line.axis {
        ParameterAxis::U => cross_of_ranges(g_range, other_range),
        ParameterAxis::V => cross_of_ranges(other_range, g_range),
    };
    // The axis is the middle of the ranges of w, which lies within their reach of w itself: Δ grows by it.
    let mid = Vec3::new(
        (w[0].lo() + w[0].hi()) / 2.0,
        (w[1].lo() + w[1].hi()) / 2.0,
        (w[2].lo() + w[2].hi()) / 2.0,
    );
    let reach = [w[0].reach_from(mid.x), w[1].reach_from(mid.y), w[2].reach_from(mid.z)];
    let rounding = (reach[0] * reach[0] + reach[1] * reach[1] + reach[2] * reach[2]).root();
    let off = r_g * (UpperBound::length(other) + r_other) + UpperBound::length(g) * r_other + rounding;
    let least = LowerBound::length_over(Range::coordinates_of(mid));
    if !least.exceeds(off) {
        return None;
    }
    // √(|w|² − Δ²) from below, as √((|w| − Δ) |w|).
    let across = least.minus(off).times(least).root();
    let axis = (mid * sign).normalized()?;
    Some(NormalCone::new(axis, UpperBound::angle(off, across).value()))
}

/// The bound of the angle between the normals of S and of a patch F that is not rational over its region and a lower
/// bound of |S_u × S_v| there, from the bounds `du` and `dv` of the deviation of the first derivatives and two vectors
/// `fu`, `fv` near the derivatives of F (those at the middle; see the module): with r_u the largest distance of a
/// coefficient of F_u from `fu` and |F_u| the largest length of one (F_u lies in their convex hull), likewise for v,
/// N = |fu × fv| − r_u · |F_v| − |fu| · r_v is a lower bound of |F_u × F_v| over the region, and Δ = δ_u (|F_v| + δ_v) +
/// |F_u| δ_v bounds |S_u × S_v − F_u × F_v|; the angle is arcsin(Δ / N) = atan2(Δ, √(N² − Δ²)), π where N does not
/// exceed Δ (no bound), and |S_u × S_v| ≥ N − Δ. Every quantity rounded outward: the coefficients of F_u and F_v as the
/// exact differences of the control points times the degree over the width ([`derivative_coefficients`]), N and its
/// parts down, Δ and the angle up.
fn normal_bounds(patch: &Patch, fu: Vec3, fv: Vec3, du: UpperBound, dv: UpperBound) -> (UpperBound, f64) {
    let spread = |along_u: bool, middle: Vec3| {
        let middle = Range::coordinates_of(middle);
        let (mut largest, mut farthest) = (UpperBound::ZERO, UpperBound::ZERO);
        derivative_coefficients(patch, along_u, |c| {
            largest = largest.larger(UpperBound::length_over(c));
            let off: [Range; 3] = std::array::from_fn(|k| c[k].minus(middle[k]));
            farthest = farthest.larger(UpperBound::length_over(off));
        });
        (largest, farthest)
    };
    let (u_length, u_change) = spread(true, fu);
    let (v_length, v_change) = spread(false, fv);
    let least = LowerBound::length_over(cross_of_ranges(Range::coordinates_of(fu), Range::coordinates_of(fv)))
        .minus(u_change * v_length)
        .minus(UpperBound::length(fu) * v_change);
    let off = du * (v_length + dv) + u_length * dv;
    if !least.exceeds(off) {
        return (UpperBound::HALF_TURN, 0.0);
    }
    // √(N² − Δ²) from below, as √((N − Δ)(N + Δ)) with N + Δ ≥ N.
    let across = least.minus(off).times(least).root();
    (UpperBound::angle(off, across), least.minus(off).value())
}

/// Calls `visit` with the ranges of the coordinates of each Bernstein coefficient of the first derivative of a patch
/// that is not rational along u (`along_u`) or v, as [`Patch::partial_coefficients`] gives them, rounded outward: the
/// difference of neighbouring control points times the degree over the width of the region, each operation on
/// ranges, so that the exact coefficient lies in them.
///
/// # Preconditions
/// The patch is not rational and has a width in the direction.
fn derivative_coefficients(patch: &Patch, along_u: bool, mut visit: impl FnMut([Range; 3])) {
    let (p, q) = (patch.degree_u, patch.degree_v);
    let region = patch.region();
    let (degree, lo, hi, rows, columns) = if along_u {
        (p, region.min.x, region.max.x, p, q + 1)
    } else {
        (q, region.min.y, region.max.y, p + 1, q)
    };
    let scale = Range::point(degree as f64).over(Range::point(hi).minus(Range::point(lo)));
    for i in 0..rows {
        for j in 0..columns {
            let next = if along_u { (i + 1, j) } else { (i, j + 1) };
            let (a, b) = (
                patch.points[patch.index(next.0, next.1)],
                patch.points[patch.index(i, j)],
            );
            let (a, b) = (Range::coordinates_of(a), Range::coordinates_of(b));
            visit(std::array::from_fn(|k| a[k].minus(b[k]).times(scale)));
        }
    }
}

/// The approximation by an exact piece of the surface with the cone `normal_cone` of its normals: no deviation; the
/// second derivatives and the least normal from the coefficients where the piece is not rational
/// ([`Patch::mixed_derivative_bounds`], [`normal_bounds`]), ∞ and 0 (no statement) where it is.
///
/// # Preconditions
/// `patch` is the surface over its region, which has a width in both directions; `normal_cone` holds the normals of
/// the surface over it.
///
/// # Cost
/// O(1) arithmetic on the coefficients, no allocation.
pub(crate) fn exact_approximation(patch: Patch, normal_cone: NormalCone) -> Approximation {
    let (second_derivatives, least_normal) = if patch.is_rational() {
        ([f64::INFINITY; 3], 0.0)
    } else {
        let middle = patch.region().center();
        let (_, fu, fv) = patch.derivatives_at(middle.x, middle.y);
        let second = patch.mixed_derivative_bounds(2);
        let second = [second[2], second[1], second[0]];
        (
            second,
            normal_bounds(&patch, fu, fv, UpperBound::ZERO, UpperBound::ZERO).1,
        )
    };
    Approximation {
        patch,
        deviation: DeviationBounds::EXACT,
        second_derivatives,
        least_normal,
        normal_cone,
    }
}

/// The Taylor patch of `s` over `region` with its certified bounds (see the module): of degree 3 where the bounds of
/// the fourth derivatives are finite over the region, of degree 2 where only those of the third are
/// ([`HigherDerivativeBounds::remainder_order`]); empty where the type has no bounds or neither order is finite.
///
/// # Preconditions
/// `region` lies in the domain of `s`, is bounded and has a width in both directions.
///
/// # Cost
/// One evaluation of the derivatives of `s` up to the third (degree 3) or the second order (degree 2) at the middle,
/// one call of [`SurfaceEval::higher_derivative_bounds`], and O(1) arithmetic on the 16 coefficients; no allocation.
pub(crate) fn taylor_patch(s: &impl SurfaceEval, region: Box2) -> Option<Approximation> {
    let bounds = s.higher_derivative_bounds(region)?;
    let order = bounds.remainder_order()?;
    let middle = region.center();
    let d = s.derivatives(middle.x, middle.y, order.len() - 2);
    let (patch, deviation, [fu, fv]) = summed_taylor(&[TaylorTerm::new(&d, order, 1.0)], region);
    let (a, b) = half_widths(region, middle);
    let second_derivatives = second_derivative_bounds(&d, bounds.third, a, b);
    Some(certified(patch, deviation, [fu, fv], second_derivatives, || {
        // Where the patch makes no statement the region may touch a pole, whose cone follows from the second order (the
        // derivatives at the middle reach it for either degree).
        s.singularities(region)
            .into_iter()
            .filter(|line| line.kind == SingularityKind::Pole)
            .find_map(|line| pole_cone(&d, bounds.third, second_derivatives, region, line))
            .unwrap_or_else(NormalCone::all)
    }))
}

/// A summand of a function that a Taylor patch approximates ([`summed_taylor`]): `factor` times a function f, given by
/// its derivatives at the middle of the region up to the total order k − 1 and bounds of its derivatives of the order k
/// over the region.
///
/// Invariant: `bounds` has k + 1 entries, 2 ≤ k ≤ 4, `bounds[i]` bounds |∂uⁱ ∂vᵏ⁻ⁱ f| over the region and is finite;
/// `at` holds the derivatives up to the order k − 1 at the middle of the region. Established by [`TaylorTerm::new`]
/// (the order and the finiteness) and its caller (that the bounds and the derivatives are those of f there).
///
/// # Cost
/// Two references and a number, on the stack.
pub(crate) struct TaylorTerm<'a> {
    at: &'a SurfaceDerivatives,
    bounds: &'a [UpperBound],
    factor: f64,
}

impl<'a> TaylorTerm<'a> {
    /// The term `factor` · f with the derivatives `at` of f at the middle of the region and the bounds `bounds` of its
    /// derivatives of the order k = bounds.len() − 1 over the region.
    ///
    /// # Preconditions
    /// 2 ≤ k ≤ 4, every bound finite, `at` up to the order k − 1 at least, `factor` finite (asserted).
    pub(crate) fn new(at: &'a SurfaceDerivatives, bounds: &'a [UpperBound], factor: f64) -> TaylorTerm<'a> {
        let k = bounds.len().wrapping_sub(1);
        assert!(
            (2..=TAYLOR_DEGREE + 1).contains(&k) && bounds.iter().all(|b| b.is_finite()) && factor.is_finite(),
            "a Taylor term has finite bounds of an order from 2 to 4 and a finite factor, got {bounds:?} and {factor}"
        );
        assert!(
            at.order() + 1 >= k,
            "a Taylor term has its derivatives up to the order {}, got them up to {}",
            k - 1,
            at.order()
        );
        TaylorTerm { at, bounds, factor }
    }
}

/// The patch Σₜ cₜ · Tₜ over `region` with the factors cₜ of the terms and Tₜ the Taylor polynomial of the function of
/// the term t about the middle of the region, of the degree kₜ − 1 its bounds allow, and the bounds of its deviation
/// from Σₜ cₜ · fₜ: in position Σₜ |cₜ| · Rₜ with Rₜ the remainder of the term (see the module), along u and along v
/// likewise one order lower, each plus what the Bernstein form strays ([`bernstein_of`]). The coefficient of a
/// derivative is the sum of those of the terms that reach its order. So a sum whose summands have bounds of different
/// orders, such as an offset surface S + d · n whose normal has bounds one order below those of S, gets each summand
/// to its own degree, where a Taylor polynomial of the sum would stop at the lowest.
///
/// # Returns
/// The patch, the bounds of its deviation in position, along u and along v, and the first derivatives of the sum at
/// the middle as summed.
///
/// # Cost
/// O(1) arithmetic per term and the some 400 operations of [`bernstein_of`]; no allocation.
pub(crate) fn summed_taylor(terms: &[TaylorTerm], region: Box2) -> (Patch, [UpperBound; 3], [Vec3; 2]) {
    let middle = region.center();
    let (a, b) = half_widths(region, middle);
    let mut c = [[Vec3::ZERO; 4]; 4];
    let mut deviation = [UpperBound::ZERO; 3];
    for term in terms {
        let k = term.bounds.len() - 1;
        for (i, row) in c.iter_mut().enumerate().take(k) {
            for (j, slot) in row.iter_mut().enumerate().take(k - i) {
                *slot = *slot + term.at.at(i, j) * term.factor;
            }
        }
        let size = UpperBound::new(term.factor.abs());
        let remainders = [
            remainder(term.bounds, a, b),
            remainder(&term.bounds[1..], a, b),
            remainder(&term.bounds[..k], a, b),
        ];
        deviation = std::array::from_fn(|n| deviation[n] + size * remainders[n]);
    }
    let (patch, stray) = bernstein_of(&c, region, middle);
    (
        patch,
        std::array::from_fn(|n| deviation[n] + stray[n]),
        [c[1][0], c[0][1]],
    )
}

/// The approximation of a surface by `patch`, which deviates from it by at most `deviation` in position, along u and
/// along v: the bound of the angle between their normals and a lower bound of the length of the normal of the surface
/// ([`normal_bounds`], about the derivatives `first` of the surface at the middle of the region), the cone of the
/// normals of the patch widened by that angle, or `cone()` where the coefficients of its normal make no statement, and
/// the bounds `second_derivatives` of the second derivatives of the surface over the region.
///
/// # Preconditions
/// `patch` is not rational; `cone()` holds every normal of the surface over the region of the patch.
///
/// # Cost
/// The hulls of the derivatives of the patch and the cone of the coefficients of its normal, O(degree⁴); no
/// allocation.
pub(crate) fn certified(
    patch: Patch,
    [position, u_derivative, v_derivative]: [UpperBound; 3],
    [fu, fv]: [Vec3; 2],
    second_derivatives: [f64; 3],
    cone: impl FnOnce() -> NormalCone,
) -> Approximation {
    let (normal_angle, least_normal) = normal_bounds(&patch, fu, fv, u_derivative, v_derivative);
    // The normals of the patch lie in the cone of the coefficients of its normal; those of S within the angle of them.
    let patch_cone = patch.normal_coefficients([false; 4]).cone();
    let normal_cone = if patch_cone.is_all() {
        cone()
    } else {
        NormalCone::new(patch_cone.axis(), widened_angle(patch_cone.half_angle(), normal_angle))
    };
    Approximation {
        patch,
        deviation: DeviationBounds {
            position,
            u_derivative,
            v_derivative,
            normal_angle,
        },
        second_derivatives,
        least_normal,
        normal_cone,
    }
}

/// The bounds of the higher of two orders whose bounds are all finite, `higher` before `lower`: those a Taylor
/// polynomial takes its remainder from, for the degree one below. Empty where neither is.
pub(crate) fn finite_order<'a>(higher: &'a [UpperBound], lower: &'a [UpperBound]) -> Option<&'a [UpperBound]> {
    let finite = |b: &[UpperBound]| b.iter().all(|x| x.is_finite());
    if finite(higher) {
        Some(higher)
    } else if finite(lower) {
        Some(lower)
    } else {
        None
    }
}

/// Bounds of |(g ∘ f)⁽ᵏ⁾| for k = 1 … 4 (entry k − 1) from bounds gₖ of |g⁽ᵏ⁾| over the image (`outer`) and fₖ of
/// |f⁽ᵏ⁾| (`inner`), by the rule of Faà di Bruno with every term by its magnitude: g₁f₁; g₂f₁² + g₁f₂; g₃f₁³ +
/// 3g₂f₁f₂ + g₁f₃; g₄f₁⁴ + 6g₃f₁²f₂ + g₂(3f₂² + 4f₁f₃) + g₁f₄. A bound of ∞ stays in the terms it enters and leaves
/// those where its factor vanishes; every operation rounded up ([`UpperBound`]). E.g. a curve
/// under the map of its parameter, or a guide along the run of its parameter.
///
/// # Cost
/// O(1), some twenty operations.
pub(crate) fn composed_bounds(outer: [UpperBound; 4], inner: [UpperBound; 4]) -> [UpperBound; 4] {
    let [g1, g2, g3, g4] = outer;
    let [f1, f2, f3, f4] = inner;
    let n = UpperBound::new;
    [
        g1 * f1,
        g2 * (f1 * f1) + g1 * f2,
        g3 * (f1 * f1 * f1) + n(3.0) * (g2 * (f1 * f2)) + g1 * f3,
        g4 * (f1 * f1 * f1 * f1)
            + n(6.0) * (g3 * (f1 * f1 * f2))
            + g2 * (n(3.0) * (f2 * f2) + n(4.0) * (f1 * f3))
            + g1 * f4,
    ]
}

/// Bounds of |S_uu|, |S_uv| and |S_vv| over a region, in this order, from the derivatives `point` at a point p₀ of the
/// region (up to the second order at least; the Taylor patches take its middle, the proof of a piece an end) and the
/// bounds `third` of the third ones over it (`third[i]` bounds |∂uⁱ ∂v³⁻ⁱ S|), with `reach_u` and `reach_v` bounds of
/// |u − u₀| and |v − v₀| over the region, its reaches from p₀ (about the middle its half widths): a second derivative
/// at p differs from that at p₀ by at most the bounds of its derivatives along u and along v times those reaches, by
/// the mean value theorem along the segment from p₀ to p, which the region holds as a rectangle, the second
/// derivatives being Lipschitz with the bounds of the third ones ([`HigherDerivativeBounds`]). A direction without
/// width adds nothing, also with a bound of ∞. Rounded up: the lengths at p₀ and
/// every operation ([`UpperBound`]).
///
/// # Preconditions
/// `point` holds the second derivatives at a point of the region.
///
/// # Cost
/// O(1).
pub(crate) fn second_derivative_bounds(
    point: &SurfaceDerivatives,
    third: [UpperBound; 4],
    reach_u: UpperBound,
    reach_v: UpperBound,
) -> [f64; 3] {
    let t = third;
    let at = |i: usize, j: usize| UpperBound::length(point.at(i, j));
    [
        at(2, 0) + t[3] * reach_u + t[2] * reach_v,
        at(1, 1) + t[2] * reach_u + t[1] * reach_v,
        at(0, 2) + t[1] * reach_u + t[0] * reach_v,
    ]
    .map(UpperBound::value)
}

/// Bounds of |(S ∘ c)⁽ᵏ⁾| for k = 1 … 4 (entry k − 1) of a curve c(t) = (u(t), v(t)) on a surface S, from the bounds
/// `partials` of the partial derivatives of S over a region that holds the curve (`partials[m − 1][i]` bounds
/// |∂uⁱ ∂vᵐ⁻ⁱ S|, i ≤ m) and the bounds `inner` per coordinate of the derivatives of c (`inner[k − 1]` bounds
/// (|u⁽ᵏ⁾|, |v⁽ᵏ⁾|)), by the rule of Faà di Bruno in two variables: (S ∘ c)′ = DS[c′], (S ∘ c)″ = D²S[c′, c′] +
/// DS[c″], (S ∘ c)‴ = D³S[c′, c′, c′] + 3 D²S[c′, c″] + DS[c‴], (S ∘ c)⁗ = D⁴S[c′⁴] + 6 D³S[c′, c′, c″] +
/// 3 D²S[c″, c″] + 4 D²S[c′, c‴] + DS[c⁗], each form DᵐS[w₁, …, wₘ] bounded by the sum over the choices of the
/// coordinate u or v of each wⱼ of the bound of the partial derivative with as many u ([`form_bound`]). A bound of ∞
/// stays in the terms it enters and leaves those where its factor vanishes, so a coordinate in
/// which the curve does not move asks nothing of the surface across it; every operation rounded up. The univariate rule ([`composed_bounds`]) is
/// the special case of a curve along u.
///
/// # Cost
/// O(1), some 200 operations.
pub(crate) fn composed_surface_bounds(partials: [[UpperBound; 5]; 4], inner: [Vec2; 4]) -> [UpperBound; 4] {
    let [g1, g2, g3, g4] = inner;
    let form = |m: usize, w: &[Vec2]| form_bound(&partials[m - 1][..=m], w);
    let n = UpperBound::new;
    let (one, two) = composed_rates(&partials[0][..2], &partials[1][..3], g1, g2);
    [
        one,
        two,
        form(3, &[g1, g1, g1]) + n(3.0) * form(2, &[g1, g2]) + form(1, &[g3]),
        form(4, &[g1, g1, g1, g1])
            + n(6.0) * form(3, &[g1, g1, g2])
            + n(3.0) * form(2, &[g2, g2])
            + n(4.0) * form(2, &[g1, g3])
            + form(1, &[g4]),
    ]
}

/// Speed and acceleration bounds for a Surface or a partial derivative along a PCurve.
/// `first` and `second` bound the next two orders of partials in increasing order of u.
pub(crate) fn composed_rates(
    first: &[UpperBound],
    second: &[UpperBound],
    speed: Vec2,
    acceleration: Vec2,
) -> (UpperBound, UpperBound) {
    (
        form_bound(first, &[speed]),
        form_bound(second, &[speed, speed]) + form_bound(first, &[acceleration]),
    )
}

/// A bound of |DᵐS[w₁, …, wₘ]| with m = `w.len()` from the bounds `partials` of the partial derivatives of the order m
/// (`partials[i]` bounds |∂uⁱ ∂vᵐ⁻ⁱ S|) and the bounds `w` per coordinate of the vectors: the form expands into the sum
/// over the choices of a coordinate of each vector, each term a partial derivative with as many u as choices of u
/// times the product of the chosen coordinates. The sum of those products over the choices with i of u is the
/// coefficient eᵢ of Uⁱ in the product of the polynomials xⱼ U + yⱼ V of the vectors, so the bound is Σᵢ partialsᵢ · eᵢ,
/// the coefficients built factor by factor; rounded up. A coefficient that no choice reaches, all of whose products
/// hold a coordinate 0, is 0, and leaves out an unbounded partial derivative.
///
/// # Preconditions
/// 1 ≤ m ≤ 4; `partials` has m + 1 entries; every entry is not negative.
///
/// # Cost
/// O(m²) operations on bounds, no allocation.
pub(crate) fn form_bound(partials: &[UpperBound], w: &[Vec2]) -> UpperBound {
    let m = w.len();
    let mut coefficients = [UpperBound::ZERO; FORM_ORDERS + 1];
    coefficients[0] = UpperBound::new(1.0);
    for (j, v) in w.iter().enumerate() {
        let (x, y) = (UpperBound::new(v.x), UpperBound::new(v.y));
        for i in (0..=j + 1).rev() {
            let with_v = coefficients[i] * y;
            coefficients[i] = if i == 0 {
                with_v
            } else {
                with_v + coefficients[i - 1] * x
            };
        }
    }
    (0..=m).map(|i| partials[i] * coefficients[i]).sum()
}

/// The highest order of a form of [`form_bound`]: that of the rule of Faà di Bruno to the fourth derivative
/// ([`composed_surface_bounds`]).
const FORM_ORDERS: usize = 4;

impl HigherDerivativeBounds {
    /// The larger of the two bounds in every entry: the bounds over the union of the regions of both.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn larger(self, other: HigherDerivativeBounds) -> HigherDerivativeBounds {
        HigherDerivativeBounds {
            third: std::array::from_fn(|i| self.third[i].larger(other.third[i])),
            fourth: std::array::from_fn(|i| self.fourth[i].larger(other.fourth[i])),
        }
    }

    /// The smaller of the two bounds in every entry: for two bounds over the same region, which both hold, so the
    /// smaller does.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn smaller(self, other: HigherDerivativeBounds) -> HigherDerivativeBounds {
        HigherDerivativeBounds {
            third: std::array::from_fn(|i| self.third[i].smaller(other.third[i])),
            fourth: std::array::from_fn(|i| self.fourth[i].smaller(other.fourth[i])),
        }
    }
}

/// The bounds of the higher derivatives over `region` by `bounds`, over the halves of `region` in v where they come out
/// unbounded, down to `halvings` halvings, and the largest of the halves: for a surface whose bounds come from interval
/// arithmetic on a map of v, which over a wide range in v may enclose a divisor that never is 0 by a range that holds 0
/// (a chord or a tangent that turns far). `bounds` gives the bounds over one piece and whether its fourth ones may be
/// finite at all (no third derivative of its parts may jump within the piece); a piece is halved where its third bounds
/// are unbounded, or its fourth ones while they may be finite. Empty where `bounds` is empty over a piece.
///
/// # Preconditions
/// `region` is bounded and not empty.
///
/// # Cost
/// One call of `bounds` over a region whose bounds are finite; at most 2^(`halvings` + 1) − 1 otherwise.
pub(crate) fn bounds_over_halves(
    region: Box2,
    halvings: usize,
    bounds: &impl Fn(Box2) -> Option<(HigherDerivativeBounds, bool)>,
) -> Option<HigherDerivativeBounds> {
    let (found, smooth) = bounds(region)?;
    let finite = |b: &[UpperBound]| b.iter().all(|x| x.is_finite());
    let (v0, v1) = (region.min.y, region.max.y);
    if (finite(&found.third) && (finite(&found.fourth) || !smooth)) || halvings == 0 || is_sliver(v0, v1) {
        return Some(found);
    }
    let middle = (v0 + v1) / 2.0;
    let lower = Box2::new(region.min, Vec2::new(region.max.x, middle));
    let upper = Box2::new(Vec2::new(region.min.x, middle), region.max);
    Some(bounds_over_halves(lower, halvings - 1, bounds)?.larger(bounds_over_halves(upper, halvings - 1, bounds)?))
}

/// A polynomial piece of a curve over [t0, t1] with the same parametrization and certified bounds of its deviation
/// from the curve over that range, at equal parameters, in position and in the first derivative.
///
/// Invariant: the range of `segment` is the range asked; |C(t) − F(t)| ≤ `deviation` and |C′(t) − F′(t)| ≤
/// `slope_deviation` for every t of it. Established by [`crate::Curve::approximate`].
///
/// # Cost
/// A [`Segment`] on the stack, about 0.7 KB.
#[derive(Clone, Copy, Debug)]
pub struct CurveApproximation {
    /// The piece, polynomial, in Bernstein form over the range.
    pub segment: Segment<Vec3>,
    /// The bound of |C − F| over the range, in mm.
    pub deviation: f64,
    /// The bound of |C′ − F′| over the range, in mm per unit of the parameter.
    pub slope_deviation: f64,
}

impl CurveApproximation {
    /// Bernstein coefficients of the signed distance level of `support`
    /// at `offset` along the polynomial segment, with outward rounding.
    /// The caller accounts for the approximation error in the choice of
    /// offset. Returns the number of coefficients written or None where
    /// the support has no such level.
    ///
    /// # Parameters
    /// - `support` provides the implicit equation.
    /// - `offset` is the requested signed distance in length units.
    /// - `out` receives the coefficient intervals in ascending Bernstein index.
    ///
    /// # Returns
    /// The size of the written prefix, or `None` when the level cannot be bounded this way.
    ///
    /// # Preconditions
    /// The offset is finite. The segment is the polynomial Taylor piece
    /// from [`crate::Curve::approximate`].
    ///
    /// # Cost
    /// As for [`crate::Implicit::level_along`] up to a cubic. No allocation.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane, Surface};
    /// # use pm_numerics::Vec3;
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// use pm_geometry::{Curve, LEVEL_POINTS, Line};
    /// use pm_numerics::Range;
    ///
    /// let line = Curve::Line(Line::new(Vec3::Z, Vec3::X));
    /// let fit = line.approximate(0.0, 2.0).expect("a straight segment");
    /// let mut bounds = [Range::point(0.0); LEVEL_POINTS];
    /// let support = plane.implicit().expect("a plane has a signed distance");
    /// let n = fit.level_along(support, 0.5, &mut bounds).expect("plane level");
    /// // The line is one unit above the plane, above the requested half-unit offset.
    /// assert!(n > 0 && bounds[..n].iter().all(|b| b.lo() > 0.0));
    /// ```
    pub fn level_along(
        &self,
        support: crate::Implicit<'_>,
        offset: f64,
        out: &mut [Range; crate::LEVEL_POINTS],
    ) -> Option<usize> {
        let mut points = [Vec3::ZERO; TAYLOR_DEGREE + 1];
        let count = self.segment.degree() + 1;
        assert!(
            count <= points.len() && !self.segment.is_rational(),
            "a polynomial Taylor piece up to a cubic"
        );
        for (point, p) in points.iter_mut().zip(self.segment.hull()) {
            *point = p;
        }
        let weights = [1.0; TAYLOR_DEGREE + 1];
        support.level_along(&points[..count], &weights[..count], offset, out)
    }
}

/// The cubic Taylor piece of `curve` over [t0, t1] about its middle with the certified bound of its deviation: the
/// remainder of Lagrange M₄ · a⁴ / 4! with a the half width and M₄ the bound of |C⁗| over the range
/// ([`CurveEval::derivative_bounds_to_fourth`]); where that is not finite (a knot within the range), the quadratic
/// piece with M₃ · a³ / 3!; with a the reach of the middle as computed and every operation rounded up. The argument of
/// [`taylor_patch`] in one variable. The derivative of the piece is the Taylor polynomial of C′ one degree lower, so
/// the same remainder one order lower bounds its deviation: M₄ · a³ / 3!, or M₃ · a² / 2!. Empty where the curve has
/// no bounds of its higher derivatives or neither order is finite.
///
/// # Preconditions
/// t0 < t1, both finite, in the domain of the curve.
///
/// # Cost
/// One evaluation of the derivatives of the curve up to the third order, one call of
/// [`CurveEval::derivative_bounds_to_fourth`], O(16) arithmetic; no allocation.
pub(crate) fn taylor_segment(curve: &impl CurveEval, t0: f64, t1: f64) -> Option<CurveApproximation> {
    let [_, _, third, fourth] = curve.derivative_bounds_to_fourth(t0, t1)?;
    let a = (t1 - t0) / 2.0;
    let middle = t0 + a;
    let reach = Range::new(t0, t1).reach_from(middle);
    let (order, bound) = if fourth.is_finite() {
        (4, fourth)
    } else if third.is_finite() {
        (3, third)
    } else {
        return None;
    };
    let d = curve.derivatives(middle, order - 1);
    // The Taylor coefficients dₖ = C⁽ᵏ⁾(m) / k! in t − m = (t1 − t0)(s − ½), expanded in powers of s ∈ [0, 1]:
    // (s − ½)ᵏ = Σⱼ C(k, j) sʲ (−½)ᵏ⁻ʲ.
    let mut power = [Vec3::ZERO; TAYLOR_DEGREE + 1];
    let width = t1 - t0;
    let power_of = |x: f64, n: usize| (0..n).fold(1.0, |p, _| p * x);
    for (k, factorial) in FACTORIALS.iter().enumerate().take(order) {
        let coefficient = d.at(k) * (power_of(width, k) / factorial);
        for (j, slot) in power.iter_mut().enumerate().take(k + 1) {
            *slot = *slot + coefficient * (binomial(k, j) * power_of(-0.5, k - j));
        }
    }
    let mut points = [Vec3::ZERO; TAYLOR_DEGREE + 1];
    power_to_bernstein(&power, &mut points);
    Some(CurveApproximation {
        segment: Segment::polynomial(t0, t1, &points),
        deviation: (bound * reach.power(order))
            .over(LowerBound::new(FACTORIALS[order]))
            .value(),
        slope_deviation: (bound * reach.power(order - 1))
            .over(LowerBound::new(FACTORIALS[order - 1]))
            .value(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// True if the bound `bound` lies at or above `exact` and within the rounding upward of a few operations of it.
    fn rounded_up_from(bound: f64, exact: f64) -> bool {
        exact <= bound && bound <= exact * (1.0 + 16.0 * f64::EPSILON)
    }

    #[test]
    fn the_chain_rule_in_two_variables_along_u_is_that_in_one() {
        // A curve along u asks for the derivatives of the surface along u only, whatever those across it are: the
        // univariate rule of Faà di Bruno with the outer bounds of the pure derivatives along u, up to the rounding
        // upward, which the two rules apply to differently grouped terms.
        let outer = [2.0, 3.0, 5.0, 7.0];
        let inner = [1.5, 0.5, 0.25, 0.125];
        let partials = std::array::from_fn(|m| {
            let mut row = [f64::INFINITY; 5];
            row[m + 1] = outer[m];
            row
        });
        let along = inner.map(|x| Vec2::new(x, 0.0));
        let up = |b: [f64; 4]| b.map(UpperBound::new);
        let partials5 = |p: [[f64; 5]; 4]| p.map(|r| r.map(UpperBound::new));
        let univariate = composed_bounds(up(outer), up(inner)).map(UpperBound::value);
        for (two, one) in composed_surface_bounds(partials5(partials), along)
            .map(UpperBound::value)
            .into_iter()
            .zip(univariate)
        {
            assert!(
                rounded_up_from(two, one) || rounded_up_from(one, two),
                "{two} against {one}"
            );
        }
        // Along v the same with the derivatives across.
        let partials = std::array::from_fn(|m| {
            let mut row = [f64::INFINITY; 5];
            row[0] = outer[m];
            row
        });
        let across = composed_surface_bounds(partials5(partials), inner.map(|x| Vec2::new(0.0, x)));
        for (two, one) in across.map(UpperBound::value).into_iter().zip(univariate) {
            assert!(
                rounded_up_from(two, one) || rounded_up_from(one, two),
                "{two} against {one}"
            );
        }
        // The exact values of the rule, which the rounded bounds hold: g₁f₁ = 3, g₂f₁² + g₁f₂ = 7.75.
        assert!(rounded_up_from(univariate[0], 3.0) && rounded_up_from(univariate[1], 7.75));
    }

    #[test]
    fn a_form_is_bounded_by_every_choice_of_a_coordinate_of_each_vector() {
        // D²S[a, b] with |S_vv| ≤ 1, |S_uv| ≤ 2, |S_uu| ≤ 3: 3 a_u b_u + 2 (a_u b_v + a_v b_u) + a_v b_v.
        let (a, b) = (Vec2::new(1.0, 2.0), Vec2::new(3.0, 5.0));
        assert!(rounded_up_from(
            form_bound(&[1.0, 2.0, 3.0].map(UpperBound::new), &[a, b]).value(),
            3.0 * 3.0 + 2.0 * (5.0 + 6.0) + 10.0
        ));
        // A coordinate of 0 leaves out what an unbounded derivative across it would add.
        assert!(rounded_up_from(
            form_bound(&[UpperBound::INFINITY, UpperBound::new(2.0)], &[Vec2::new(4.0, 0.0)]).value(),
            8.0
        ));
        // The coefficients against the sum over every choice of a coordinate of each vector, the definition, for
        // forms up to the fourth order of vectors in general position and with a coordinate 0 against an unbounded
        // partial derivative.
        let vectors = [
            Vec2::new(0.3, 1.7),
            Vec2::new(2.5, 0.1),
            Vec2::new(1.0 / 3.0, 0.0),
            Vec2::new(0.9, 4.25),
        ];
        let partials = [0.5, 1.25, 3.0, 0.1, 7.0].map(UpperBound::new);
        for m in 1..=4 {
            let w = &vectors[..m];
            let choices: f64 = (0..1_usize << m)
                .map(|choice| {
                    let us = (0..m).filter(|j| choice >> j & 1 == 1).count();
                    let product: f64 = (0..m)
                        .map(|j| if choice >> j & 1 == 1 { w[j].x } else { w[j].y })
                        .product();
                    partials[us].value() * product
                })
                .sum();
            let bound = form_bound(&partials[..=m], w).value();
            assert!(
                bound >= choices && bound <= choices * (1.0 + 1e-14),
                "order {m}: {bound} against {choices}"
            );
        }
        let along_u = [Vec2::new(2.0, 0.0), Vec2::new(3.0, 0.0)];
        let unbounded = [UpperBound::INFINITY, UpperBound::INFINITY, UpperBound::new(5.0)];
        assert!(rounded_up_from(form_bound(&unbounded, &along_u).value(), 30.0));
    }

    #[test]
    fn a_bound_from_the_middle_holds_the_half_widths_as_computed() {
        // The middle of [0.1, 0.7] rounds; the reach about it covers both ends.
        let region = Box2::new(Vec2::new(0.1, -3.0), Vec2::new(0.7, 1e-300));
        let middle = region.center();
        let (a, b) = half_widths(region, middle);
        assert!(a.value() >= middle.x - 0.1 && a.value() >= 0.7 - middle.x);
        assert!(b.value() >= middle.y + 3.0 && b.value() >= 1e-300 - middle.y);
        // The remainder of a constant bound over a square: M · (a² / 2 + a b + b² / 2) = 2 M a² at a = b.
        let r = remainder(&[UpperBound::new(1.0); 3], UpperBound::new(0.5), UpperBound::new(0.5));
        assert!(rounded_up_from(r.value(), 0.5));
        assert_eq!(widened_angle(0.25, UpperBound::ZERO), 0.25);
        assert!(widened_angle(0.1, UpperBound::new(0.2)) >= 0.1 + 0.2);
    }

    #[test]
    fn the_bernstein_form_of_a_polynomial_about_the_middle_has_its_values() {
        let mut c = [[Vec3::ZERO; 4]; 4];
        c[0][0] = Vec3::new(1.0, 2.0, 3.0);
        c[1][0] = Vec3::new(0.5, 0.0, 0.0);
        c[0][2] = Vec3::new(0.0, 0.25, 0.0);
        c[2][1] = Vec3::new(0.0, 0.0, 2.0);
        c[3][0] = Vec3::new(-1.0, 0.0, 0.0);
        c[0][3] = Vec3::new(0.0, 0.0, 1.5);
        let region = Box2::new(Vec2::new(1.0, -2.0), Vec2::new(1.5, -1.0));
        // About the centre and about a point off it: the expansion holds the polynomial about the point it is given at.
        for middle in [region.center(), Vec2::new(1.3, -1.6)] {
            check_bernstein_form(&c, region, middle);
        }
        // The general case of the bound: the enclosure of the exact coefficients on ranges, about middles off the
        // centre and with derivatives that are no binary fractions, lies within the bound of every coefficient.
        let mut d = [[Vec3::ZERO; 4]; 4];
        for (i, row) in d.iter_mut().enumerate() {
            for (j, slot) in row.iter_mut().enumerate().take(4 - i) {
                *slot = Vec3::new(0.1 * (i + 1) as f64, -0.3 / (j + 1) as f64, 1.7 + (i * j) as f64 / 7.0);
            }
        }
        for (region, middle) in [
            (region, Vec2::new(1.3, -1.6)),
            (
                Box2::new(Vec2::new(100.1, 7.3), Vec2::new(100.2, 7.7)),
                Vec2::new(100.15, 7.5),
            ),
        ] {
            let (patch, [stray, along_u, along_v]) = bernstein_of(&d, region, middle);
            let enclosure = bernstein_on_ranges(&d, region, middle);
            for (k, exact) in enclosure.iter().enumerate() {
                let p = patch.points[k];
                let reach = [p.x, p.y, p.z]
                    .iter()
                    .zip(exact)
                    .map(|(&x, r)| r.reach_from(x).value())
                    .fold(0.0, f64::max);
                assert!(reach <= stray.value(), "{reach} beyond the bound {stray:?}");
            }
            assert!(stray.value() < 1e-11, "{stray:?}");
            let width = region.max - region.min;
            assert!(
                along_u.value() >= 6.0 / width.x * stray.value() && along_v.value() >= 6.0 / width.y * stray.value()
            );
        }
    }

    /// The Bernstein coefficients of [`bernstein_of`] enclosed on ranges rounded outward, in the order of the places of
    /// the patch: the general case its counted bound is checked against.
    fn bernstein_on_ranges(d: &[[Vec3; 4]; 4], region: Box2, middle: Vec2) -> Vec<[Range; 3]> {
        let point = Range::point;
        let table = |alpha: Range, beta: Range| -> [[Range; 4]; 4] {
            let power = |x: Range, n: usize| (0..n).fold(point(1.0), |p, _| p.times(x));
            std::array::from_fn(|i| {
                std::array::from_fn(|k| {
                    (0..=i.min(k))
                        .fold(point(0.0), |sum, m| {
                            let ratio = point(binomial(k, m)).over(point(binomial(TAYLOR_DEGREE, m)));
                            sum.plus(
                                power(alpha, i - m)
                                    .times(power(beta, m))
                                    .scaled(binomial(i, m))
                                    .times(ratio),
                            )
                        })
                        .over(point(FACTORIALS[i]))
                })
            })
        };
        let u = table(
            point(region.min.x).minus(point(middle.x)),
            point(region.max.x).minus(point(region.min.x)),
        );
        let v = table(
            point(region.min.y).minus(point(middle.y)),
            point(region.max.y).minus(point(region.min.y)),
        );
        let mut out = Vec::new();
        for k in 0..=TAYLOR_DEGREE {
            for l in 0..=TAYLOR_DEGREE {
                let mut sum = [point(0.0); 3];
                for (row, ui) in d.iter().zip(&u) {
                    for (dij, vj) in row.iter().zip(&v) {
                        let w = ui[k].times(vj[l]);
                        let c = Range::coordinates_of(*dij);
                        sum = std::array::from_fn(|n| sum[n].plus(c[n].times(w)));
                    }
                }
                out.push(sum);
            }
        }
        out
    }

    /// The patch of [`bernstein_of`] for the polynomial coefficients `c` (the derivatives over the factorials) about
    /// `middle` has the values of the polynomial.
    fn check_bernstein_form(c: &[[Vec3; 4]; 4], region: Box2, middle: Vec2) {
        let d: [[Vec3; 4]; 4] =
            std::array::from_fn(|i| std::array::from_fn(|j| c[i][j] * (FACTORIALS[i] * FACTORIALS[j])));
        let (patch, [stray, ..]) = bernstein_of(&d, region, middle);
        // The counted bound: some fifty units of the sums of the magnitudes, about 10⁻¹³ here.
        assert!(stray.value() < 1e-12, "{stray:?}");
        for (u, v) in [(1.0, -2.0), (1.5, -1.0), (1.2, -1.3), (1.25, -1.5)] {
            let (du, dv) = (u - middle.x, v - middle.y);
            let mut expected = Vec3::ZERO;
            for (i, row) in c.iter().enumerate() {
                for (j, cij) in row.iter().enumerate() {
                    expected = expected + *cij * ((0..i).fold(1.0, |p, _| p * du) * (0..j).fold(1.0, |p, _| p * dv));
                }
            }
            let (point, ..) = patch.derivatives_at(u, v);
            assert!(
                point.dist(expected) < 1e-14,
                "{point:?} against {expected:?} at ({u}, {v})"
            );
        }
    }

    #[test]
    fn the_remainder_sums_the_terms_of_the_order() {
        // k = 2: M₀ b² / 2 + M₁ a b + M₂ a² / 2.
        let r = remainder(
            &[1.0, 2.0, 3.0].map(UpperBound::new),
            UpperBound::new(0.5),
            UpperBound::new(0.25),
        );
        assert!(rounded_up_from(
            r.value(),
            0.0625 / 2.0 + 2.0 * 0.125 + 3.0 * 0.25 / 2.0
        ));
        let zero = remainder(
            &[UpperBound::ZERO, UpperBound::INFINITY, UpperBound::ZERO],
            UpperBound::new(0.5),
            UpperBound::ZERO,
        );
        assert_eq!(zero, UpperBound::ZERO);
    }

    #[test]
    fn composed_bounds_are_those_of_a_composition_of_powers() {
        // g(y) = y⁴ about y = 1 with |g⁽ᵏ⁾| ≤ 4, 12, 24, 24 and f(x) = 1 + 2x with f′ = 2: (g ∘ f)⁽ᵏ⁾ = 2ᵏ g⁽ᵏ⁾.
        let composed = |outer: [f64; 4], inner: [f64; 4]| {
            composed_bounds(outer.map(UpperBound::new), inner.map(UpperBound::new)).map(UpperBound::value)
        };
        assert_eq!(
            composed([4.0, 12.0, 24.0, 24.0], [2.0, 0.0, 0.0, 0.0]),
            [8.0, 48.0, 192.0, 384.0]
        );
        // The identity outside, f inside: the bounds of f.
        assert_eq!(
            composed([1.0, 0.0, 0.0, 0.0], [2.0, 3.0, 4.0, 5.0]),
            [2.0, 3.0, 4.0, 5.0]
        );
        // A fourth bound of ∞ stays in the fourth; a third derivative of 0 inside keeps it out of the third.
        let b = composed([1.0, 1.0, 1.0, f64::INFINITY], [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(b, [1.0, 1.0, 1.0, f64::INFINITY]);
    }

    #[test]
    fn larger_bounds_take_the_larger_entry_and_smaller_ones_the_smaller() {
        let bounds = |third: [f64; 4], fourth: [f64; 5]| HigherDerivativeBounds {
            third: third.map(UpperBound::new),
            fourth: fourth.map(UpperBound::new),
        };
        let a = bounds([1.0, 5.0, 0.0, 2.0], [0.0, 1.0, 2.0, 3.0, 4.0]);
        let b = bounds([2.0, 1.0, 0.0, 2.0], [f64::INFINITY, 0.0, 0.0, 0.0, 5.0]);
        let c = a.larger(b);
        assert_eq!(c.third.map(UpperBound::value), [2.0, 5.0, 0.0, 2.0]);
        assert_eq!(c.fourth.map(UpperBound::value), [f64::INFINITY, 1.0, 2.0, 3.0, 5.0]);
        let d = a.smaller(b);
        assert_eq!(d.third.map(UpperBound::value), [1.0, 1.0, 0.0, 2.0]);
        assert_eq!(d.fourth.map(UpperBound::value), [0.0, 0.0, 0.0, 0.0, 4.0]);
    }

    #[test]
    fn bounds_unbounded_over_a_region_are_taken_over_its_halves() {
        // Bounds finite only over pieces of v no wider than 1/4: two halvings of [0, 1], the largest of the pieces.
        let calls = std::cell::Cell::new(0);
        let bounds = |r: Box2| {
            calls.set(calls.get() + 1);
            let width = r.max.y - r.min.y;
            let b = UpperBound::new(if width <= 0.25 { r.max.y } else { f64::INFINITY });
            Some((
                HigherDerivativeBounds {
                    third: [b; 4],
                    fourth: [b; 5],
                },
                true,
            ))
        };
        let whole = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
        let found = bounds_over_halves(whole, 6, &bounds).expect("bounds");
        assert_eq!(found.third, [UpperBound::new(1.0); 4]);
        assert_eq!(calls.get(), 7);
        // No halving left: the unbounded bounds as they are.
        assert_eq!(
            bounds_over_halves(whole, 0, &bounds).expect("bounds").third,
            [UpperBound::INFINITY; 4]
        );
        // Fourth bounds that may not be finite (a third derivative jumps) are not halved for.
        let jumping = |_: Box2| {
            Some((
                HigherDerivativeBounds {
                    third: [UpperBound::new(1.0); 4],
                    fourth: [UpperBound::INFINITY; 5],
                },
                false,
            ))
        };
        assert_eq!(
            bounds_over_halves(whole, 6, &jumping).expect("bounds").fourth,
            [UpperBound::INFINITY; 5]
        );
    }

    #[test]
    fn levels_on_a_taylor_piece_use_the_polynomial_before_its_error() {
        use crate::{Curve, Frame, Line, Sphere, Surface};
        let line = Curve::Line(Line::new(Vec3::Y, Vec3::X));
        let support = Surface::Sphere(Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap(), 1.0));
        let level = support.implicit().unwrap();
        let piece = line.approximate(-1., 1.).unwrap();
        let mut out = [Range::point(0.0); crate::LEVEL_POINTS];
        let n = piece.level_along(level, -0.5, &mut out).unwrap();
        assert!(out[..n].iter().all(|c| c.lo() > 0.0));
        let n = piece.level_along(level, -2.0, &mut out).unwrap();
        assert!(out[..n].iter().all(|c| c.lo() > 0.0));
        let torus = Surface::Torus(crate::Torus::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap(),
            2.0,
            1.0,
        ));
        assert!(piece.level_along(torus.implicit().unwrap(), 1.5, &mut out).is_none());
    }

    #[test]
    fn a_taylor_segment_holds_its_curve_within_its_deviation() {
        use crate::{Circle, Curve, Frame, Line};
        let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 0.6, 0.8)));
        let exact = line.approximate(-2.0, 5.0).expect("a line has bounds");
        assert_eq!(exact.deviation, 0.0);
        let frame = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("a frame");
        let circle = Curve::Circle(Circle::new(frame, 3.0));
        let mut last = f64::INFINITY;
        for (curve, t0, t1) in [
            (&line, -2.0, 5.0),
            (&circle, 0.3, 1.3),
            (&circle, 0.3, 0.8),
            (&circle, 0.3, 0.55),
        ] {
            let a = curve.approximate(t0, t1).expect("bounds");
            for k in 0..=20 {
                let t = t0 + (t1 - t0) * k as f64 / 20.0;
                let off = curve.eval(t).dist(a.segment.value(t));
                assert!(off <= a.deviation + 1e-12, "{off} > {} at {t}", a.deviation);
                // The derivative of the piece within its slope deviation of that of the curve.
                let slope = curve.derivative(t).dist(a.segment.value_and_derivative(t).1);
                assert!(
                    slope <= a.slope_deviation + 1e-12,
                    "{slope} > {} at {t}",
                    a.slope_deviation
                );
            }
            if curve == &circle {
                // Halving the range lowers the bound by the fourth power of two.
                assert!(
                    a.deviation < last / 15.0 || last.is_infinite(),
                    "{} after {last}",
                    a.deviation
                );
                last = a.deviation;
            }
        }
    }

    #[test]
    fn a_restricted_approximation_is_the_patch_cut_with_the_bounds_of_the_whole() {
        use crate::{Frame, Surface, Torus};
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let torus = Surface::Torus(Torus::new(frame, 5.0, 2.0));
        let region = Box2::new(Vec2::new(0.2, 0.1), Vec2::new(0.8, 0.9));
        let whole = torus.approximate(region).expect("a torus has a Taylor patch");
        let part = Box2::new(Vec2::new(0.3, 0.4), Vec2::new(0.5, 0.6));
        let cut = whole.restricted(part);
        assert_eq!(cut.patch.region(), part);
        assert_eq!(cut.deviation, whole.deviation);
        assert_eq!(cut.second_derivatives, whole.second_derivatives);
        assert!(
            cut.normal_cone.half_angle() < whole.normal_cone.half_angle(),
            "a smaller part has a narrower cone: {:?} against {:?}",
            cut.normal_cone,
            whole.normal_cone
        );
        // The general case: the same patch over the part, its bounds holding for the surface there.
        for i in 0..=8 {
            for j in 0..=8 {
                let (u, v) = (0.3 + 0.2 * f64::from(i) / 8.0, 0.4 + 0.2 * f64::from(j) / 8.0);
                let (p, ..) = cut.patch.derivatives_at(u, v);
                let (q, ..) = whole.patch.derivatives_at(u, v);
                assert!(p.dist(q) < 1e-12, "{p:?} against {q:?}");
                assert!(p.dist(torus.eval(u, v)) <= cut.deviation.position.value() + 1e-12);
                assert!(cut.normal_cone.contains(torus.normal(u, v)));
            }
        }
    }
}
