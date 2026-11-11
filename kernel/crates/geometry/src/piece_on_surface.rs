//! The certified deviation of a quintic piece of a curve from a surface on which it is meant to lie: for a piece C(s)
//! in space and its curve a(s) in the parameter plane of a surface S over one local parameter s ∈ [0, 1], an upper
//! bound of sup |E(s)| with E = S ∘ a − C, the distance at equal parameters that the check of an edge measures and its
//! tolerance has to cover ([`PieceOnSurface::deviation_on`]). The piece of an intersection curve between two nodes
//! with its curve on either surface takes it, and so does a span of the fit of a blend surface with its contact curve
//! and the contact parameters on a support (E = S(p(s)) − C(s)): it asks of the piece only its Bézier points, and of
//! the surface only its values at the two ends and the bounds of its higher derivatives over the box of the piece in
//! its parameter plane, which every surface with Taylor patches gives.
//!
//! **Certificate.** Let H be the cubic Hermite interpolation of E over [0, 1]: H and H′ equal E and E′ at s = 0 and at
//! s = 1. Then E(s) − H(s) = E[0, 0, 1, 1, s] · s² (s − 1)², and the divided difference of the fourth order is
//! ∫ B(x) E⁗(x) dx / 4! with B the B-spline over the knots 0, 0, 1, 1, s, which is not negative and has the integral 1
//! (its Peano kernel, the formula of Hermite and Genocchi). That holds coordinate by coordinate, so for the vector
//! |E[0, 0, 1, 1, s]| ≤ sup |E⁗| / 4!; with s² (1 − s)² ≤ 1/16, at s = ½, |E − H| ≤ sup |E⁗| / 384. H itself is
//! E(0) h₀₀ + E′(0) h₁₀ + E(1) h₀₁ + E′(1) h₁₁ with h₀₀ = (1 + 2s)(1 − s)², h₁₀ = s (1 − s)², h₀₁ = s² (3 − 2s),
//! h₁₁ = −s² (1 − s): h₀₀ and h₀₁ are not negative and sum to 1, and |h₁₀|, |h₁₁| ≤ 4/27 (at s = ⅓ and ⅔), so
//! |H| ≤ ρ = max(|E(0)|, |E(1)|) + 4/27 · (|E′(0)| + |E′(1)|). Together sup |E| ≤ ρ + M / 384 for every bound M of
//! |E⁗| over the piece.
//!
//! - **The ends.** E(0) = S(a₀) − C₀ and E′(0) = S_u u′ + S_v v′ − C′ with a′(0) = 5 (a₁ − a₀) and C′(0) = 5 (C₁ − C₀)
//!   from the first two Bézier points, E(1) and E′(1) alike from the last two. Where the ends lie on the surface and
//!   the rates of the curve in the parameter plane give the tangent in space, ρ is the rounding of the data.
//! - **C⁗** is 5 · 4 · 3 · 2 times a convex combination of the differences of the fourth order of the Bézier points
//!   of C (its fourth hodograph): at most the larger length of the two.
//! - **(S ∘ a)⁗** by the rule of Faà di Bruno in two variables ([`composed_surface_bounds`]) from bounds of the
//!   partial derivatives of S of the orders 1 to 4 over the box B of the Bézier points of a, which holds a(s) (the
//!   convex hull), and the bounds per coordinate of a⁽ᵏ⁾ from the hodographs of a. The orders 3 and 4 are those of the
//!   surface over B ([`SurfaceEval::higher_derivative_bounds`]), the same source as its Taylor patches. The orders 2
//!   and 1 come from the ends, without an evaluation inside: by the mean value theorem along the segment from an end e
//!   to a point p of B (convex, and it holds e), |S_uu(p)| ≤ |S_uu(e)| + |S_uuu| r_u + |S_uuv| r_v with r the reach of
//!   B from e in each coordinate ([`second_derivative_bounds`], which holds from any point of the region with the
//!   reaches from it), and then |S_u(p)| ≤ |S_u(e)| + |S_uu| r_u + |S_uv| r_v with the bounds of the second order over
//!   B; the smaller bound of the two ends.
//! - M = bound of |(S ∘ a)⁗| + bound of |C⁗|.
//!
//! The local parameter: a piece over [t₀, t₁] of its own parameter t of length h is the same piece over s = (t − t₀)
//! / h, d/ds = h d/dt, and M h⁴ / 384 with M a bound in t is the number M / 384 with M a bound in s. So the piece is
//! given by its Bézier points alone, and the bound falls with the fourth power of the length of the piece through the
//! hodographs.
//!
//! Rounding: every quantity is computed with its operations rounded outward ([`Range`], [`UpperBound`]): the
//! differences at the ends and the rates on ranges, the hodographs of both pieces on ranges
//! ([`derivative_coefficient_ranges`]), the reaches, the chain rule and the sums up, 4/27 up; the bounds of the
//! higher derivatives are rounded up by the types themselves. So the bound holds for the piece as given, its Bézier
//! points taken exactly, and for the surface as evaluated at the ends. Not added: the error of the evaluation of the
//! surface and its derivatives at the two ends, which belongs to the evaluator of each type (some units in the last
//! place of the point), as for the Taylor patches; a piece given in another form than its Bézier points (the power
//! basis of a fit) adds the rounding of its conversion.
//!
//! **No proof** ([`NoProof`]): where the box of the curve in the parameter plane leaves the domain of the surface,
//! where the surface has no bounds of its higher derivatives over it (a guided loft across a joint of its guide, a
//! sweep across a join of the pieces of its spine, an extrusion of a curve without bounds), and where those of the
//! fourth order are not finite (a knot of a NURBS, a node of a loft, a join of the pieces of a fit within the box): no
//! number then. A piece that lies in one piece of each surface, its nodes on the lines across which a derivative may
//! jump, has a proof wherever its surface has bounds; every type has them, the analytic ones up to their poles and
//! apexes, across which lies no domain.
//!
//! Decision: here in `pm-geometry`, beside the certificate of a Taylor patch ([`crate::approximation`]). The proof
//! rests on the bounds of the higher derivatives of the surfaces, the chain rule of a curve on a surface and the
//! hodographs on ranges of this crate, and the blend surface of this crate proves its contact curves with it.
//! Rejected: `pm-geometric-algorithms`, where the tracing of an intersection curve is to live, out of reach of the
//! blend surface; a method of a surface, which would have to name a piece of a curve; the bounds of the first and the
//! second order from [`SurfaceEval::derivative_bounds`] and an evaluation at the middle, as a curve on a surface takes
//! them ([`crate::SurfaceCurve`]): the one evaluation inside the piece that the proof may not make, and the reach from
//! an end is at most twice the half width, in terms of the lower orders.
//!
//! Rejected: the Taylor patch of the surface over the box composed with the quintic (a polynomial of degree 30 whose
//! Bernstein coefficients bound it): of the same order, but over the box of a piece that runs obliquely the deviation
//! of the patch is up to sixteen times the remainder of the Hermite interpolation along the curve; a proof of the
//! sixth order, the full remainder of the quintic, which needs bounds of the sixth derivatives that no surface gives.
//!
//! Quality: the bound of M sums the bounds of |(S ∘ a)⁗| and |C⁗|, where E⁗ is their difference. C interpolates the
//! curve that S ∘ a approximates, so the two nearly cancel: E is a deviation of the sixth order in the length of the
//! piece, while the bound falls with the fourth. The ratio of the bound to the deviation therefore grows with the
//! square of the ratio of the radius of curvature to the length of the piece, fourfold per halving; no norm bound of
//! the derivatives of a surface sees that cancellation. And even with |E⁗| itself the remainder is twelve times the
//! largest value of a deviation of the shape c · s³ (1 − s)³, the shape of the error of a quintic Hermite interpolation
//! (whose fourth derivative reaches 72 c at the ends against c / 64 in the middle). The tests of this module measure
//! both per type of surface, and what the bounds of each surface add.

use pm_numerics::{Box2, LowerBound, Range, UpperBound, Vec2, Vec3};

use crate::approximation::{composed_surface_bounds, second_derivative_bounds};
use crate::bernstein::derivative_coefficient_ranges;
use crate::derivatives::SurfaceDerivatives;
use crate::eval::SurfaceEval;
use crate::pieces::{PIECE_DEGREE, PIECE_POINTS};

/// The divisor of the remainder of the cubic Hermite interpolation over [0, 1]: 4! = 24 of the divided difference of
/// the fourth order times 16, the reciprocal of the largest value of s² (1 − s)², at s = ½. Follows from the
/// mathematics (see the module).
const HERMITE_REMAINDER_DIVISOR: f64 = 384.0;

/// The largest magnitude of the cubic Hermite basis functions of the slopes over [0, 1], s (1 − s)² at s = ⅓ and
/// s² (1 − s) at s = ⅔: 4/27, as numerator and denominator, so that the quotient is rounded up where it is used.
/// Follows from the mathematics.
const SLOPE_BASIS_PEAK: (f64, f64) = (4.0, 27.0);

/// The orders of the derivatives of a piece that its hodographs give, 0 to 4: five, up to the fourth, which the
/// remainder of the cubic Hermite interpolation needs.
const ORDERS: usize = 5;

/// The local parameter of a piece, s ∈ [0, 1], as the range of its Bernstein form.
const UNIT: (f64, f64) = (0.0, 1.0);

/// A quintic piece of a curve in space and its curve in the parameter plane of a surface over one local parameter
/// s ∈ [0, 1], each by its six Bézier points: C(s) = Σᵢ B₅ᵢ(s) · `space[i]` and a(s) = Σᵢ B₅ᵢ(s) · `plane[i]`. E.g. the
/// piece of an intersection curve between two nodes with its curve on one of the two surfaces, or a span of a contact
/// curve of a blend surface with the contact parameters on a support. A piece over [t₀, t₁] of its own parameter is
/// the same piece over s = (t − t₀) / (t₁ − t₀); its Bézier points do not depend on the parameter.
///
/// Invariant: none beyond its coordinates, which are the data of the piece taken exactly; what
/// [`PieceOnSurface::deviation_on`] asks of them it states.
///
/// # Cost
/// 240 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PieceOnSurface {
    /// The Bézier points of the curve in space, C.
    pub space: [Vec3; PIECE_POINTS],
    /// The Bézier points of the curve in the parameter plane of the surface, a.
    pub plane: [Vec2; PIECE_POINTS],
}

/// The certified deviation of a [`PieceOnSurface`] from its surface, sup over s ∈ [0, 1] of |S(a(s)) − C(s)|, with
/// the terms it is made of (see [`crate::piece_on_surface`]).
///
/// Invariant: `bound` is `ends` + (`surface_fourth` + `curve_fourth`) / 384, each operation rounded up; every term
/// bounds what it names for the piece as given and the surface as evaluated at its ends. Established by
/// [`PieceOnSurface::deviation_on`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PieceDeviation {
    /// sup |S(a(s)) − C(s)| ≤ `bound`, in mm.
    pub bound: UpperBound,
    /// ρ, the largest magnitude of the cubic Hermite interpolation of the deviation and its slope at both ends, in mm:
    /// what the ends add, about the rounding of the data where they lie on the surface with matching rates. It does
    /// not fall with the length of the piece.
    pub ends: UpperBound,
    /// M_S, a bound of |(S ∘ a)⁗| over the piece in its local parameter s, in mm: the part of the bound of |E⁗| that
    /// the bounds of the derivatives of the surface give, and the measure of their quality against the derivative
    /// itself. It falls with the fourth power of the length of the piece.
    pub surface_fourth: UpperBound,
    /// M_C, a bound of |C⁗| over the piece in s, in mm, from the Bézier points of the curve in space: the other part.
    pub curve_fourth: UpperBound,
}

/// Why a [`PieceOnSurface`] has no proof of its deviation: the surface gives no bound over the box of the piece in its
/// parameter plane that the remainder needs. No number stands for it; the caller puts a node where the piece crosses
/// a line of the surface, or reports the piece as unproven.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoProof {
    /// The box of the Bézier points of the curve in the parameter plane does not lie wholly in the domain of the
    /// surface ([`crate::Domain::is_whole`]): e.g. a piece at the end of the data of a blend surface whose control
    /// points stick out, or one across the apex of a cone.
    BeyondDomain,
    /// The surface has no bounds of its higher derivatives over the box ([`SurfaceEval::higher_derivative_bounds`]):
    /// a guided loft across a joint of the chain of its guide, a sweep across a join of the pieces of its spine, a
    /// curve without bounds as a profile.
    NoBound,
    /// The bounds of the fourth derivatives of the surface are not finite over the box: a third derivative may jump
    /// within it, at a knot of a NURBS surface, a node of a loft or a join of the pieces of a fit.
    Joint,
}

impl PieceOnSurface {
    /// A certified upper bound of the deviation sup |S(a(s)) − C(s)| of the piece from `surface` over s ∈ [0, 1], from
    /// the deviation and its slope at both ends and the remainder of the cubic Hermite interpolation inside (see
    /// [`crate::piece_on_surface`]): ρ + M / 384, with M bounding |(S ∘ a)⁗| by the chain rule over the box of the
    /// curve in the parameter plane and |C⁗| by the Bézier points.
    ///
    /// # Parameters
    /// - `surface`: the surface S on which the piece is meant to lie, with a the curve in its parameter plane.
    ///
    /// # Returns
    /// The bound with its two terms. It holds for the piece as given and for the surface as evaluated at the two ends.
    ///
    /// # Preconditions
    /// Every Bézier point is finite; the points in the parameter plane do not all coincide (the piece moves on the
    /// surface).
    ///
    /// # Errors
    /// [`NoProof::BeyondDomain`] where the box of the points in the parameter plane, widened to a width in both
    /// directions where it has none in one ([`Box2::with_width`]), does not lie wholly in the domain of the surface;
    /// [`NoProof::NoBound`] where the surface has no bounds of its higher derivatives over it; [`NoProof::Joint`]
    /// where those of the fourth order are not finite there.
    ///
    /// # Cost
    /// Two evaluations of the surface up to the second order, at the ends, and no other; one domain and one call of
    /// [`SurfaceEval::higher_derivative_bounds`] over the box; the hodographs of both pieces on ranges, O(degree²)
    /// operations each, and the chain rule, some 200 operations. No allocation here; what the surface allocates for
    /// its bounds it allocates.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, PieceOnSurface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // The flat patch S(u, v) = (u, v, 0), and a straight piece on it lifted by 1 µm: the deviation is the lift,
    /// // everywhere, and so is the bound, which comes from the ends alone (S ∘ a and C are straight lines, whose
    /// // fourth derivatives vanish), up to the rounding of the evaluation and of the bound itself.
    /// let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("a linear knot vector"));
    /// let corner = |u: f64, v: f64| Vec3::new(u, v, 0.0);
    /// let corners = vec![corner(0.0, 0.0), corner(0.0, 1.0), corner(1.0, 0.0), corner(1.0, 1.0)];
    /// let flat = NurbsSurface::new(knots.clone(), knots, corners, Vec::new()).expect("a bilinear patch");
    /// let plane: [Vec2; 6] = std::array::from_fn(|i| Vec2::new(0.25 + i as f64 / 16.0, 0.25 + i as f64 / 8.0));
    /// let piece = PieceOnSurface { space: plane.map(|p| Vec3::new(p.x, p.y, 0.001)), plane };
    /// let deviation = piece.deviation_on(&flat).expect("a patch has bounds of its derivatives");
    /// let bound = deviation.bound.value();
    /// assert!(bound >= 0.001 && bound - 0.001 < 1e-15, "{bound}");
    /// ```
    pub fn deviation_on<S: SurfaceEval + ?Sized>(&self, surface: &S) -> Result<PieceDeviation, NoProof> {
        assert!(
            self.space.iter().all(|p| p.is_finite()) && self.plane.iter().all(|p| p.is_finite()),
            "the Bézier points of a piece on a surface are finite, got {self:?}"
        );
        let region = Box2::from_points(self.plane).with_width().unwrap_or_else(|| {
            panic!(
                "a piece on a surface moves in its parameter plane, got its points all at {:?}",
                self.plane[0]
            )
        });
        if !surface.domain(region).is_whole(region) {
            return Err(NoProof::BeyondDomain);
        }
        let bounds = surface.higher_derivative_bounds(region).ok_or(NoProof::NoBound)?;
        if !bounds.third.iter().chain(&bounds.fourth).all(|b| b.is_finite()) {
            return Err(NoProof::Joint);
        }
        let (first, last) = (self.plane[0], self.plane[PIECE_DEGREE]);
        let ends = [
            surface.derivatives(first.x, first.y, 2),
            surface.derivatives(last.x, last.y, 2),
        ];
        let rho = self.end_interpolation(&ends);
        let surface_fourth = self.surface_fourth(region, bounds.third, bounds.fourth, &ends);
        let curve_fourth = self.space_fourth();
        Ok(PieceDeviation {
            bound: rho + (surface_fourth + curve_fourth).over(LowerBound::new(HERMITE_REMAINDER_DIVISOR)),
            ends: rho,
            surface_fourth,
            curve_fourth,
        })
    }

    /// ρ = max(|E(0)|, |E(1)|) + 4/27 · (|E′(0)| + |E′(1)|), the bound of the cubic Hermite interpolation of the
    /// deviation at the ends (see the module), from the derivatives `ends` of the surface at the first and the last
    /// point in the parameter plane: the deviations and the slopes on ranges, rounded outward, their lengths up.
    fn end_interpolation(&self, ends: &[SurfaceDerivatives; 2]) -> UpperBound {
        let n = PIECE_DEGREE;
        let (gap_start, slope_start) = end_terms(
            &ends[0],
            self.space[0],
            [self.plane[0], self.plane[1]],
            [self.space[0], self.space[1]],
        );
        let (gap_end, slope_end) = end_terms(
            &ends[1],
            self.space[n],
            [self.plane[n - 1], self.plane[n]],
            [self.space[n - 1], self.space[n]],
        );
        let peak = UpperBound::new(SLOPE_BASIS_PEAK.0).over(LowerBound::new(SLOPE_BASIS_PEAK.1));
        gap_start.larger(gap_end) + (slope_start + slope_end) * peak
    }

    /// A bound of |(S ∘ a)⁗| over the piece in s, by the chain rule in two variables ([`composed_surface_bounds`]):
    /// the partial derivatives of the orders 1 and 2 over `region` from the derivatives `ends` at the two ends
    /// ([`lower_order_bounds`]), those of the orders 3 and 4 the bounds `third` and `fourth` of the surface over it,
    /// and the derivatives of a per coordinate from its hodographs ([`PieceOnSurface::plane_rates`]).
    fn surface_fourth(
        &self,
        region: Box2,
        third: [UpperBound; 4],
        fourth: [UpperBound; 5],
        ends: &[SurfaceDerivatives; 2],
    ) -> UpperBound {
        let at = [self.plane[0], self.plane[PIECE_DEGREE]];
        let ([su, sv], [uu, uv, vv]) = lower_order_bounds(region, third, ends, at);
        let zero = UpperBound::ZERO;
        let [t0, t1, t2, t3] = third;
        let partials = [
            [sv, su, zero, zero, zero],
            [vv, uv, uu, zero, zero],
            [t0, t1, t2, t3, zero],
            fourth,
        ];
        let [.., of_fourth_order] = composed_surface_bounds(partials, self.plane_rates());
        of_fourth_order
    }

    /// Bounds of |u⁽ᵏ⁾| and |v⁽ᵏ⁾| of the curve in the parameter plane over s ∈ [0, 1] for k = 1 … 4 (entry k − 1):
    /// per coordinate the largest magnitude of the coefficients of its k-th hodograph on ranges
    /// ([`derivative_coefficient_ranges`]), which hold the derivative as convex combinations, rounded outward.
    fn plane_rates(&self) -> [Vec2; ORDERS - 1] {
        let points = self.plane.map(|p| [Range::point(p.x), Range::point(p.y)]);
        let mut rates = [Vec2::ZERO; ORDERS - 1];
        derivative_coefficient_ranges::<2, ORDERS>(&points, UNIT, UNIT, |k, coefficients| {
            if k == 0 {
                return;
            }
            let largest = |d: usize| {
                coefficients.iter().fold(UpperBound::ZERO, |l, c| {
                    l.larger(UpperBound::new(c[d].largest_magnitude()))
                })
            };
            rates[k - 1] = Vec2::new(largest(0).value(), largest(1).value());
        });
        rates
    }

    /// A bound of |C⁗| over the piece in s: the larger length of the two coefficients of the fourth hodograph of the
    /// Bézier points in space on ranges ([`derivative_coefficient_ranges`]), rounded up.
    fn space_fourth(&self) -> UpperBound {
        let points = self.space.map(Range::coordinates_of);
        let mut bound = UpperBound::ZERO;
        derivative_coefficient_ranges::<3, ORDERS>(&points, UNIT, UNIT, |k, coefficients| {
            if k == ORDERS - 1 {
                bound = coefficients
                    .iter()
                    .fold(UpperBound::ZERO, |l, c| l.larger(UpperBound::length_over(*c)));
            }
        });
        bound
    }
}

/// The deviation |E| and its slope |E′| at one end of a piece, rounded up: E = S − `point` with S the value in
/// `surface`, and E′ = S_u u′ + S_v v′ − C′ with the rates a′ = 5 (`plane[1]` − `plane[0]`) and C′ = 5 (`space[1]` −
/// `space[0]`) from the two Bézier points at the end, in the order of s. Every operation on ranges, rounded outward.
///
/// # Parameters
/// - `surface`: the derivatives of the surface up to the first order at least, at the end of the curve in the parameter
///   plane.
/// - `point`: the end of the curve in space.
/// - `plane`: the two Bézier points of the curve in the parameter plane at the end, in the order of s.
/// - `space`: the two Bézier points of the curve in space at the end, in the order of s.
fn end_terms(
    surface: &SurfaceDerivatives,
    point: Vec3,
    plane: [Vec2; 2],
    space: [Vec3; 2],
) -> (UpperBound, UpperBound) {
    let n = PIECE_DEGREE as f64;
    let rate = |a: f64, b: f64| Range::point(b).minus(Range::point(a)).scaled(n);
    let (value, end) = (Range::coordinates_of(surface.at(0, 0)), Range::coordinates_of(point));
    let gap: [Range; 3] = std::array::from_fn(|k| value[k].minus(end[k]));
    let (du, dv) = (rate(plane[0].x, plane[1].x), rate(plane[0].y, plane[1].y));
    let (su, sv) = (
        Range::coordinates_of(surface.at(1, 0)),
        Range::coordinates_of(surface.at(0, 1)),
    );
    let slope: [Range; 3] = std::array::from_fn(|k| {
        su[k]
            .times(du)
            .plus(sv[k].times(dv))
            .minus(rate(space[0].component(k), space[1].component(k)))
    });
    (UpperBound::length_over(gap), UpperBound::length_over(slope))
}

/// Bounds of |S_u|, |S_v| and of |S_uu|, |S_uv|, |S_vv| over `region` from the derivatives `ends` of the surface up to
/// the second order at the points `at` of the region and the bounds `third` of the third derivatives over it, without
/// an evaluation inside the region: from each end the second derivatives by [`second_derivative_bounds`] with the
/// reaches of the region from that end, then the first ones by the mean value theorem with those of the second order
/// over the region, |S_u(p)| ≤ |S_u(e)| + |S_uu| r_u + |S_uv| r_v and |S_v(p)| ≤ |S_v(e)| + |S_uv| r_u + |S_vv| r_v;
/// per entry the smaller bound of the two ends, both of which hold over the whole region. Rounded up.
///
/// # Parameters
/// - `region`: the box over which the bounds hold; convex, so the segment from an end to each of its points lies in it.
/// - `third`: the bounds of |∂uⁱ ∂v³⁻ⁱ S| over `region` (`third[i]`).
/// - `ends`: the derivatives of the surface up to the second order at the two points `at`.
/// - `at`: two points of `region`.
fn lower_order_bounds(
    region: Box2,
    third: [UpperBound; 4],
    ends: &[SurfaceDerivatives; 2],
    at: [Vec2; 2],
) -> ([UpperBound; 2], [UpperBound; 3]) {
    let reaches = at.map(|p| {
        (
            Range::new(region.min.x, region.max.x).reach_from(p.x),
            Range::new(region.min.y, region.max.y).reach_from(p.y),
        )
    });
    let second_from = |e: usize| {
        let (ru, rv) = reaches[e];
        second_derivative_bounds(&ends[e], third, ru, rv).map(UpperBound::new)
    };
    let (from_start, from_end) = (second_from(0), second_from(1));
    let [uu, uv, vv]: [UpperBound; 3] = std::array::from_fn(|k| from_start[k].smaller(from_end[k]));
    let first_from = |e: usize| {
        let (ru, rv) = reaches[e];
        [
            UpperBound::length(ends[e].at(1, 0)) + uu * ru + uv * rv,
            UpperBound::length(ends[e].at(0, 1)) + uv * ru + vv * rv,
        ]
    };
    let (from_start, from_end) = (first_from(0), first_from(1));
    (
        [from_start[0].smaller(from_end[0]), from_start[1].smaller(from_end[1])],
        [uu, uv, vv],
    )
}
