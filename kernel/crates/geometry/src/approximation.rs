//! The polynomial approximation of a surface over a region of its parameter plane: one patch in Bernstein form with
//! the same parametrization as the surface, and certified bounds of its deviation in position, in the first
//! derivatives and in the direction of the normal ([`Approximation`]). For the intersection of two surfaces by
//! subdivision, which works on the control points of polynomial patches (boxes, cones of normals) and widens what it
//! derives from them by the bounds, so that what it excludes is excluded for the exact surfaces too.
//!
//! **Construction.** A NURBS surface over a region within one of its pieces is that piece, cut to the region, exact
//! ([`crate::NurbsSurface`]); an extrusion of a NURBS curve within one piece of it likewise. Every other surface with
//! bounds of its higher derivatives ([`SurfaceEval::higher_derivative_bounds`]) gets the Taylor polynomial of degree
//! n − 1 about the middle of the region, n = 4 where its third derivatives are continuous over the region and n = 3
//! otherwise, as a bicubic patch ([`taylor_patch`]).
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
//! Decision: the Taylor polynomial about the middle, one evaluation of the third derivatives, as the patch. Its
//! deviation is exactly what the certificate bounds: a patch built otherwise (the bicubic Hermite patch from the
//! values and derivatives at the four corners, a fit by least squares) is certified through the same Taylor
//! polynomial, as |S − F| ≤ |S − T| + |T − F|, so its bound is never smaller, and it costs four evaluations or a grid
//! of them more. The patches of neighbouring regions do not join; the subdivision uses each one alone. Rejected: the
//! Hermite patch, which joins its neighbours C1 at no use to the search, for its cost; a certificate by the Lipschitz
//! constants of S and of the patch alone (|S − F| at the corners plus (Lip S + Lip F) times the half diagonal), whose
//! bound falls only with the width of the region, so that its ratio to the size of the region, which the search
//! compares with its target, never shrinks.
//!
//! Rounding: every bound is computed with its operations rounded outward ([`UpperBound`], [`LowerBound`], ranges of
//! [`pm_numerics::Range`]): the half widths about the middle as computed, the remainders, Δ and δ_u, δ_v up, N down,
//! the arcsine of Δ / N up by the error bound of the arctangent; the bounds of the higher derivatives the types give
//! are taken as they stand. So a bound holds for the quantities as the formula names them, not only in exact
//! arithmetic; at a pole, where N loses its digits by cancellation, it says nothing rather than something wrong. Not
//! added: the rounding of the Taylor coefficients into the Bernstein form of the patch and the error of the evaluation
//! of the derivatives at the middle, which belongs to the evaluator of each type, both about the spacing of the
//! numbers at the size of the coordinates.

use std::cmp::Ordering;
use std::f64::consts::PI;

use pm_numerics::{
    Box2, LowerBound, Range, UpperBound, Vec2, Vec3, binomial, compare_exact, cross_of_ranges, is_sliver, larger_exact,
    largest_exact, power_to_bernstein, same_parameter,
};

use crate::bernstein::{Patch, Segment};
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
const FACTORIALS: [f64; 5] = [1.0, 1.0, 2.0, 6.0, 24.0];

/// Bounds of the partial derivatives of the third and the fourth order of a surface over a region: `third[i]` bounds
/// |∂uⁱ ∂v³⁻ⁱ S|, `fourth[i]` bounds |∂uⁱ ∂v⁴⁻ⁱ S|.
///
/// Invariant: every entry is not negative. A third derivative bound holds wherever the third derivative exists, so it
/// is a Lipschitz constant of the second derivatives, which are continuous on every surface. The fourth ones hold
/// where the third derivatives are continuous over the region and are ∞ where one may jump within it (a knot of a
/// NURBS, a node of a loft, the join of two pieces of a fit). Established by the types that compute them.
///
/// # Cost
/// 72 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HigherDerivativeBounds {
    /// |∂uⁱ ∂v³⁻ⁱ S| ≤ `third[i]`.
    pub third: [f64; 4],
    /// |∂uⁱ ∂v⁴⁻ⁱ S| ≤ `fourth[i]`, ∞ where a third derivative may jump.
    pub fourth: [f64; 5],
}

/// Certified bounds of the deviation of an approximation F from its surface S over a region, at equal parameters.
///
/// Invariant: every entry is not negative; the angle lies in [0, π], π where no bound can be given. Established by
/// [`crate::Surface::approximate`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DeviationBounds {
    /// |S − F| ≤ `position`, in mm.
    pub position: f64,
    /// |S_u − F_u| ≤ `u_derivative`, in mm per unit of u.
    pub u_derivative: f64,
    /// |S_v − F_v| ≤ `v_derivative`, in mm per unit of v.
    pub v_derivative: f64,
    /// The angle between the normals S_u × S_v and F_u × F_v is at most `normal_angle`, in radians.
    pub normal_angle: f64,
}

impl DeviationBounds {
    /// No deviation: the approximation is the surface.
    pub const EXACT: DeviationBounds = DeviationBounds {
        position: 0.0,
        u_derivative: 0.0,
        v_derivative: 0.0,
        normal_angle: 0.0,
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

impl Approximation {
    /// The approximation over `part` ⊆ the region of the patch that this one gives without a new construction: the
    /// patch cut to `part` ([`Patch::subdivided`]), with the same bounds of the deviation, of the second derivatives
    /// and of the least normal, which hold over every part of the region they were proven for; and as the cone of the
    /// normals the narrower of this cone and that of the coefficients of the normal of the cut patch widened by the
    /// angle of the deviation of the normals, both of which hold every normal of the surface over `part`.
    ///
    /// Decision: the bounds of the whole region, not new ones over the part. A new approximation costs an evaluation of
    /// the third derivatives and the bounds of the higher ones (a guided loft about 20 µs), the cut patch only its
    /// coefficients; the deviation stays as it was where the part is smaller, so whoever needs it to fall with the
    /// part asks [`crate::Surface::approximate`] over it. Rejected: scaling the deviation down with the size of the
    /// part, which the remainder of the whole region does not prove.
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
fn remainder(bounds: &[f64], a: UpperBound, b: UpperBound) -> UpperBound {
    let k = bounds.len() - 1;
    (0..=k)
        .map(|i| {
            (UpperBound::new(bounds[i]) * (a.power(i) * b.power(k - i)))
                .over(LowerBound::new(FACTORIALS[i] * FACTORIALS[k - i]))
        })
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
pub(crate) fn widened_angle(half: f64, angle: f64) -> f64 {
    (UpperBound::new(half) + UpperBound::new(angle)).value()
}

/// The bicubic patch in Bernstein form over `region` of the polynomial Σ `c[i][j]` · duⁱ · dvʲ about the middle of
/// `region` (du = u − u_c, dv = v − v_c), of degree at most 3 in each variable: with s, t ∈ [0, 1] across the region,
/// du = a (2s − 1) for the half width a, expanded in powers of s and t, then the powers converted to the Bernstein
/// basis, sᵐ = Σₖ C(k, m) / C(3, m) · B₃ₖ(s).
fn bernstein_of(c: &[[Vec3; 4]; 4], region: Box2) -> Patch {
    let (a, b) = ((region.max.x - region.min.x) / 2.0, (region.max.y - region.min.y) / 2.0);
    let sign = |k: usize| if k.is_multiple_of(2) { 1.0 } else { -1.0 };
    // (a (2s − 1))ⁱ = Σₘ C(i, m) aⁱ 2ᵐ (−1)ⁱ⁻ᵐ sᵐ.
    let expansion = |i: usize, m: usize, half: f64| {
        let power = |x: f64, n: usize| (0..n).fold(1.0, |p, _| p * x);
        binomial(i, m) * power(half, i) * power(2.0, m) * sign(i - m)
    };
    // The factors of the expansion per direction, once (the same numbers as computed per term); none above the power.
    let table = |half: f64| -> [[f64; 4]; 4] {
        std::array::from_fn(|i| std::array::from_fn(|m| if m <= i { expansion(i, m, half) } else { 0.0 }))
    };
    let (along_u, along_v) = (table(a), table(b));
    let mut powers = [[Vec3::ZERO; 4]; 4];
    for (m, row) in powers.iter_mut().enumerate() {
        for (n, slot) in row.iter_mut().enumerate() {
            for (i, ci) in c.iter().enumerate().skip(m) {
                for (j, cij) in ci.iter().enumerate().skip(n) {
                    *slot = *slot + *cij * (along_u[i][m] * along_v[j][n]);
                }
            }
        }
    }
    let mut patch = Patch::new(TAYLOR_DEGREE, TAYLOR_DEGREE, region, false);
    for k in 0..=TAYLOR_DEGREE {
        for l in 0..=TAYLOR_DEGREE {
            let mut point = Vec3::ZERO;
            for (m, row) in powers.iter().enumerate().take(k + 1) {
                for (n, p) in row.iter().enumerate().take(l + 1) {
                    let factor =
                        binomial(k, m) / binomial(TAYLOR_DEGREE, m) * binomial(l, n) / binomial(TAYLOR_DEGREE, n);
                    point = point + *p * factor;
                }
            }
            let at = patch.index(k, l);
            patch.points[at] = point;
        }
    }
    patch
}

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
/// - `line`: a singular line of the surface; none unless it is a pole on a side of `region`.
///
/// # Cost
/// O(1).
fn pole_cone(
    middle: &SurfaceDerivatives,
    third: [f64; 4],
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
    let r_g = up(third[2]) * a + up(third[1]) * b;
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
fn normal_bounds(patch: &Patch, fu: Vec3, fv: Vec3, du: UpperBound, dv: UpperBound) -> (f64, f64) {
    let spread = |along_u: bool, middle: Vec3| {
        let middle = Range::coordinates_of(middle);
        let (mut largest, mut farthest) = (UpperBound::ZERO, UpperBound::ZERO);
        derivative_coefficients(patch, along_u, |c| {
            largest = largest.larger(UpperBound::length_over(c));
            let off = std::array::from_fn(|k| c[k].minus(middle[k]));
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
        return (PI, 0.0);
    }
    // √(N² − Δ²) from below, as √((N − Δ)(N + Δ)) with N + Δ ≥ N.
    let across = least.minus(off).times(least).root();
    (UpperBound::angle(off, across).value(), least.minus(off).value())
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
/// ([`Patch::mixed_derivative_bound`], [`normal_bounds`]), ∞ and 0 (no statement) where it is.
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
        let second = [
            patch.mixed_derivative_bound(2, 0),
            patch.mixed_derivative_bound(1, 1),
            patch.mixed_derivative_bound(0, 2),
        ];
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
/// the fourth derivatives are finite over the region, of degree 2 where only those of the third are; empty where the
/// type has no bounds or neither order is finite.
///
/// # Preconditions
/// `region` lies in the domain of `s`, is bounded and has a width in both directions.
///
/// # Cost
/// One evaluation of the derivatives of `s` up to the third (degree 3) or the second order (degree 2) at the middle,
/// one call of [`SurfaceEval::higher_derivative_bounds`], and O(1) arithmetic on the 16 coefficients; no allocation.
pub(crate) fn taylor_patch(s: &impl SurfaceEval, region: Box2) -> Option<Approximation> {
    let bounds = s.higher_derivative_bounds(region)?;
    let finite = |b: &[f64]| b.iter().all(|x| x.is_finite());
    let order: &[f64] = if finite(&bounds.fourth) {
        &bounds.fourth
    } else if finite(&bounds.third) {
        &bounds.third
    } else {
        return None;
    };
    let n = order.len() - 1;
    let middle = region.center();
    let d = s.derivatives(middle.x, middle.y, n - 1);
    let mut c = [[Vec3::ZERO; 4]; 4];
    for (i, row) in c.iter_mut().enumerate().take(n) {
        for (j, slot) in row.iter_mut().enumerate().take(n - i) {
            *slot = d.at(i, j) * (1.0 / (FACTORIALS[i] * FACTORIALS[j]));
        }
    }
    let patch = bernstein_of(&c, region);
    let (a, b) = half_widths(region, middle);
    let position = remainder(order, a, b);
    let u_derivative = remainder(&order[1..], a, b);
    let v_derivative = remainder(&order[..n], a, b);
    let (normal_angle, least_normal) = normal_bounds(&patch, d.at(1, 0), d.at(0, 1), u_derivative, v_derivative);
    // The normals of the patch lie in the cone of the coefficients of its normal; those of S within the angle of them.
    let patch_cone = patch.normal_coefficients([false; 4]).cone();
    let second_derivatives = second_derivative_bounds(&d, bounds.third, a, b);
    let normal_cone = if !patch_cone.is_all() {
        NormalCone::new(patch_cone.axis(), widened_angle(patch_cone.half_angle(), normal_angle))
    } else {
        // Where the patch makes no statement the region may touch a pole, whose cone follows from the second order (the
        // derivatives at the middle reach it for either degree).
        s.singularities(region)
            .into_iter()
            .filter(|line| line.kind == SingularityKind::Pole)
            .find_map(|line| pole_cone(&d, bounds.third, second_derivatives, region, line))
            .unwrap_or_else(NormalCone::all)
    };
    Some(Approximation {
        patch,
        deviation: DeviationBounds {
            position: position.value(),
            u_derivative: u_derivative.value(),
            v_derivative: v_derivative.value(),
            normal_angle,
        },
        second_derivatives,
        least_normal,
        normal_cone,
    })
}

/// The largest of `bounds`, at least `floor`: the bound of a sum over parts that each hold one of them.
pub(crate) fn largest_bound(bounds: impl Iterator<Item = f64>, floor: f64) -> f64 {
    largest_exact(
        bounds,
        floor,
        "bounds of parts of one region, the largest of which bounds all; a tie changes nothing",
    )
}

/// Bounds of |(g ∘ f)⁽ᵏ⁾| for k = 1 … 4 (entry k − 1) from bounds gₖ of |g⁽ᵏ⁾| over the image (`outer`) and fₖ of
/// |f⁽ᵏ⁾| (`inner`), by the rule of Faà di Bruno with every term by its magnitude: g₁f₁; g₂f₁² + g₁f₂; g₃f₁³ +
/// 3g₂f₁f₂ + g₁f₃; g₄f₁⁴ + 6g₃f₁²f₂ + g₂(3f₂² + 4f₁f₃) + g₁f₄. A bound of ∞ stays in the terms it enters and leaves
/// those where its factor vanishes ([`pm_numerics::product_of_bounds`]); every operation rounded up ([`UpperBound`]). E.g. a curve
/// under the map of its parameter, or a guide along the run of its parameter.
///
/// # Cost
/// O(1), some twenty operations.
pub(crate) fn composed_bounds(outer: [f64; 4], inner: [f64; 4]) -> [f64; 4] {
    let [g1, g2, g3, g4] = outer.map(UpperBound::new);
    let [f1, f2, f3, f4] = inner.map(UpperBound::new);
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
    .map(UpperBound::value)
}

/// Bounds of |S_uu|, |S_uv| and |S_vv| over a region, in this order, from the derivatives `middle` at its middle (up to
/// the second order at least) and the bounds `third` of the third ones over it (`third[i]` bounds |∂uⁱ ∂v³⁻ⁱ S|), with
/// the half widths `a` in u and `b` in v: a second derivative at p differs from that at the middle by at most the
/// bounds of its derivatives along u and along v times the half widths, by the mean value theorem along the segment
/// from the middle to p, the second derivatives being Lipschitz with the bounds of the third ones
/// ([`HigherDerivativeBounds`]). A direction without width adds nothing, also with a bound of ∞
/// ([`pm_numerics::product_of_bounds`]). Rounded up: the lengths at the middle and every operation ([`UpperBound`]).
///
/// # Preconditions
/// `middle` holds the second derivatives.
///
/// # Cost
/// O(1).
pub(crate) fn second_derivative_bounds(
    middle: &SurfaceDerivatives,
    third: [f64; 4],
    a: UpperBound,
    b: UpperBound,
) -> [f64; 3] {
    let t = third.map(UpperBound::new);
    let at = |i: usize, j: usize| UpperBound::length(middle.at(i, j));
    [
        at(2, 0) + t[3] * a + t[2] * b,
        at(1, 1) + t[2] * a + t[1] * b,
        at(0, 2) + t[1] * a + t[0] * b,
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
/// stays in the terms it enters and leaves those where its factor vanishes ([`pm_numerics::product_of_bounds`]), so a coordinate in
/// which the curve does not move asks nothing of the surface across it; every operation rounded up. The univariate rule ([`composed_bounds`]) is
/// the special case of a curve along u.
///
/// # Cost
/// O(1), some 200 operations.
pub(crate) fn composed_surface_bounds(partials: [[f64; 5]; 4], inner: [Vec2; 4]) -> [f64; 4] {
    let [g1, g2, g3, g4] = inner;
    let form = |m: usize, w: &[Vec2]| form_bound(&partials[m - 1][..=m], w);
    let n = UpperBound::new;
    [
        form(1, &[g1]),
        form(2, &[g1, g1]) + form(1, &[g2]),
        form(3, &[g1, g1, g1]) + n(3.0) * form(2, &[g1, g2]) + form(1, &[g3]),
        form(4, &[g1, g1, g1, g1])
            + n(6.0) * form(3, &[g1, g1, g2])
            + n(3.0) * form(2, &[g2, g2])
            + n(4.0) * form(2, &[g1, g3])
            + form(1, &[g4]),
    ]
    .map(UpperBound::value)
}

/// A bound of |DᵐS[w₁, …, wₘ]| with m = `w.len()` from the bounds `partials` of the partial derivatives of the order m
/// (`partials[i]` bounds |∂uⁱ ∂vᵐ⁻ⁱ S|) and the bounds `w` per coordinate of the vectors: the form expands into the sum
/// over the choices of a coordinate of each vector, each term a partial derivative with as many u as choices of u
/// times the product of the chosen coordinates; rounded up.
///
/// # Preconditions
/// 1 ≤ m ≤ 4; `partials` has m + 1 entries; every entry is not negative.
fn form_bound(partials: &[f64], w: &[Vec2]) -> UpperBound {
    let m = w.len();
    (0..1_usize << m)
        .map(|choice| {
            let (product, us) = w
                .iter()
                .enumerate()
                .fold((UpperBound::new(1.0), 0), |(product, us), (j, v)| {
                    if choice >> j & 1 == 1 {
                        (product * UpperBound::new(v.x), us + 1)
                    } else {
                        (product * UpperBound::new(v.y), us)
                    }
                });
            UpperBound::new(partials[us]) * product
        })
        .sum()
}

impl HigherDerivativeBounds {
    /// The larger of the two bounds in every entry: the bounds over the union of the regions of both.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn larger(self, other: HigherDerivativeBounds) -> HigherDerivativeBounds {
        let larger = |a: f64, b: f64| larger_exact(a, b, "bounds over two parts; the larger bounds both");
        HigherDerivativeBounds {
            third: std::array::from_fn(|i| larger(self.third[i], other.third[i])),
            fourth: std::array::from_fn(|i| larger(self.fourth[i], other.fourth[i])),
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
    let finite = |b: &[f64]| b.iter().all(|x| x.is_finite());
    let (v0, v1) = (region.min.y, region.max.y);
    if (finite(&found.third) && (finite(&found.fourth) || !smooth)) || halvings == 0 || is_sliver(v0, v1) {
        return Some(found);
    }
    let middle = (v0 + v1) / 2.0;
    let lower = Box2::new(region.min, Vec2::new(region.max.x, middle));
    let upper = Box2::new(Vec2::new(region.min.x, middle), region.max);
    Some(bounds_over_halves(lower, halvings - 1, bounds)?.larger(bounds_over_halves(upper, halvings - 1, bounds)?))
}

/// A polynomial piece of a curve over [t0, t1] with the same parametrization and a certified bound of its deviation
/// from the curve over that range, at equal parameters.
///
/// Invariant: the range of `segment` is the range asked; |C(t) − F(t)| ≤ `deviation` for every t of it. Established
/// by [`crate::Curve::approximate`].
///
/// # Cost
/// A [`Segment`] on the stack, about 0.7 KB.
#[derive(Clone, Copy, Debug)]
pub struct CurveApproximation {
    /// The piece, polynomial, in Bernstein form over the range.
    pub segment: Segment<Vec3>,
    /// The bound of |C − F| over the range, in mm.
    pub deviation: f64,
}

/// The cubic Taylor piece of `curve` over [t0, t1] about its middle with the certified bound of its deviation: the
/// remainder of Lagrange M₄ · a⁴ / 4! with a the half width and M₄ the bound of |C⁗| over the range
/// ([`CurveEval::derivative_bounds_to_fourth`]); where that is not finite (a knot within the range), the quadratic
/// piece with M₃ · a³ / 3!; with a the reach of the middle as computed and every operation rounded up. The argument of [`taylor_patch`] in one variable. Empty where the curve has no bounds of
/// its higher derivatives or neither order is finite.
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
        deviation: (UpperBound::new(bound) * reach.power(order))
            .over(LowerBound::new(FACTORIALS[order]))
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
        let univariate = composed_bounds(outer, inner);
        for (two, one) in composed_surface_bounds(partials, along).into_iter().zip(univariate) {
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
        let across = composed_surface_bounds(partials, inner.map(|x| Vec2::new(0.0, x)));
        for (two, one) in across.into_iter().zip(univariate) {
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
            form_bound(&[1.0, 2.0, 3.0], &[a, b]).value(),
            3.0 * 3.0 + 2.0 * (5.0 + 6.0) + 10.0
        ));
        // A coordinate of 0 leaves out what an unbounded derivative across it would add.
        assert!(rounded_up_from(
            form_bound(&[f64::INFINITY, 2.0], &[Vec2::new(4.0, 0.0)]).value(),
            8.0
        ));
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
        let r = remainder(&[1.0, 1.0, 1.0], UpperBound::new(0.5), UpperBound::new(0.5));
        assert!(rounded_up_from(r.value(), 0.5));
        assert_eq!(widened_angle(0.25, 0.0), 0.25);
        assert!(widened_angle(0.1, 0.2) >= 0.1 + 0.2);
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
        let patch = bernstein_of(&c, region);
        let middle = region.center();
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
        let r = remainder(&[1.0, 2.0, 3.0], UpperBound::new(0.5), UpperBound::new(0.25));
        assert!(rounded_up_from(
            r.value(),
            0.0625 / 2.0 + 2.0 * 0.125 + 3.0 * 0.25 / 2.0
        ));
        let zero = remainder(&[0.0, f64::INFINITY, 0.0], UpperBound::new(0.5), UpperBound::ZERO);
        assert_eq!(zero, UpperBound::ZERO);
    }

    #[test]
    fn the_largest_bound_is_at_least_the_floor() {
        assert_eq!(largest_bound([1.0, 3.0, 2.0].into_iter(), 0.0), 3.0);
        assert_eq!(largest_bound(std::iter::empty(), 0.5), 0.5);
    }

    #[test]
    fn composed_bounds_are_those_of_a_composition_of_powers() {
        // g(y) = y⁴ about y = 1 with |g⁽ᵏ⁾| ≤ 4, 12, 24, 24 and f(x) = 1 + 2x with f′ = 2: (g ∘ f)⁽ᵏ⁾ = 2ᵏ g⁽ᵏ⁾.
        assert_eq!(
            composed_bounds([4.0, 12.0, 24.0, 24.0], [2.0, 0.0, 0.0, 0.0]),
            [8.0, 48.0, 192.0, 384.0]
        );
        // The identity outside, f inside: the bounds of f.
        assert_eq!(
            composed_bounds([1.0, 0.0, 0.0, 0.0], [2.0, 3.0, 4.0, 5.0]),
            [2.0, 3.0, 4.0, 5.0]
        );
        // A fourth bound of ∞ stays in the fourth; a third derivative of 0 inside keeps it out of the third.
        let b = composed_bounds([1.0, 1.0, 1.0, f64::INFINITY], [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(b, [1.0, 1.0, 1.0, f64::INFINITY]);
    }

    #[test]
    fn larger_bounds_take_the_larger_entry() {
        let a = HigherDerivativeBounds {
            third: [1.0, 5.0, 0.0, 2.0],
            fourth: [0.0, 1.0, 2.0, 3.0, 4.0],
        };
        let b = HigherDerivativeBounds {
            third: [2.0, 1.0, 0.0, 2.0],
            fourth: [f64::INFINITY, 0.0, 0.0, 0.0, 5.0],
        };
        let c = a.larger(b);
        assert_eq!(c.third, [2.0, 5.0, 0.0, 2.0]);
        assert_eq!(c.fourth, [f64::INFINITY, 1.0, 2.0, 3.0, 5.0]);
    }

    #[test]
    fn bounds_unbounded_over_a_region_are_taken_over_its_halves() {
        // Bounds finite only over pieces of v no wider than 1/4: two halvings of [0, 1], the largest of the pieces.
        let calls = std::cell::Cell::new(0);
        let bounds = |r: Box2| {
            calls.set(calls.get() + 1);
            let width = r.max.y - r.min.y;
            let b = if width <= 0.25 { r.max.y } else { f64::INFINITY };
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
        assert_eq!(found.third, [1.0; 4]);
        assert_eq!(calls.get(), 7);
        // No halving left: the unbounded bounds as they are.
        assert_eq!(
            bounds_over_halves(whole, 0, &bounds).expect("bounds").third,
            [f64::INFINITY; 4]
        );
        // Fourth bounds that may not be finite (a third derivative jumps) are not halved for.
        let jumping = |_: Box2| {
            Some((
                HigherDerivativeBounds {
                    third: [1.0; 4],
                    fourth: [f64::INFINITY; 5],
                },
                false,
            ))
        };
        assert_eq!(
            bounds_over_halves(whole, 6, &jumping).expect("bounds").fourth,
            [f64::INFINITY; 5]
        );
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
                assert!(p.dist(torus.eval(u, v)) <= cut.deviation.position + 1e-12);
                assert!(cut.normal_cone.contains(torus.normal(u, v)));
            }
        }
    }
}
