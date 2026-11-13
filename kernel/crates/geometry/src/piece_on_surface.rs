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
//!   convex hull), and the bounds per coordinate of a⁽ᵏ⁾ from the hodographs of a. The orders 3 and 4 are the
//!   tightest bounds the surface gives over B ([`SurfaceEval::tight_higher_derivative_bounds`]: those of its Taylor
//!   patches, narrowed by its enclosures per coordinate where it has them). The orders 2
//!   and 1 come from the ends, without an evaluation inside: by the mean value theorem along the segment from an end e
//!   to a point p of B (convex, and it holds e), |S_uu(p)| ≤ |S_uu(e)| + |S_uuu| r_u + |S_uuv| r_v with r the reach of
//!   B from e in each coordinate ([`second_derivative_bounds`], which holds from any point of the region with the
//!   reaches from it), and then |S_u(p)| ≤ |S_u(e)| + |S_uu| r_u + |S_uv| r_v with the bounds of the second order over
//!   B; the smaller bound of the two ends.
//! - M = bound of |(S ∘ a)⁗| + bound of |C⁗|; where the surface encloses its partial derivatives per coordinate
//!   ([`SurfaceEval::derivative_enclosures`]), the smaller of that and the length of an enclosure of E⁗ with signs: the
//!   same rule on ranges, the derivatives of a as the hulls of the coefficients of its hodographs, C⁗ subtracted per
//!   coordinate before the length ([`RemainderTerms::signed_fourth`]). Bounds of lengths add the two parts where they
//!   cancel; the enclosure leaves their variation over the piece.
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

use std::cmp::Ordering;

use pm_numerics::{
    Box2, LowerBound, Range, UpperBound, Vec2, Vec3, VectorSpace, bernstein_product, binomial, compare_exact,
    smaller_exact,
};

use crate::approximation::{composed_surface_bounds, second_derivative_bounds};
use crate::bernstein::{PATCH_CAPACITY, Patch, derivative_coefficient_ranges};
use crate::derivatives::SurfaceDerivatives;
use crate::eval::{DerivativeEnclosures, NoRegion, SurfaceEval};
use crate::nurbs::{NotC2Quintics, NurbsCurve, NurbsCurve2};
use crate::pieces::{PIECE_DEGREE, PIECE_POINTS};

/// The smallest size, in mm, at which the spacing of the numbers scales the rounding of a measurement of the deviation
/// of a piece from its surface, for whoever checks a proof by measuring ([`PieceOnSurface::deviation_on`]). A choice:
/// a surface is evaluated from its definition (an origin, radii, control points), whose numbers in the parts are a
/// millimetre and more, so a point near the origin carries the rounding of numbers of that size, not of its own small
/// coordinates; below it an allowance in units of the spacing would shrink with the point and take that rounding for
/// a violation of the proof.
pub const MEASUREMENT_SIZE_FLOOR: f64 = 1.0;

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

/// The largest degree of a polynomial of the exact way ([`PieceOnSurface::exact_bound`]), the places of its arrays
/// less one: 50, so that every binomial coefficient of its products is exact in a double ([`binomial`], exact up to
/// n = 51) and so is the product of two of them in a weight (at most about 1.3·10¹⁴ < 2⁵³). A polynomial patch of the
/// degrees (p, q) with p + q ≤ 10, a rational one with p + q ≤ 9; a patch of a higher degree takes the general way.
const MOST_COMPOSED_DEGREE: usize = 50;

/// The places of a polynomial of the exact way: one more than its largest degree.
const COMPOSED_PLACES: usize = MOST_COMPOSED_DEGREE + 1;

/// What the subnormal numbers add to a coefficient of the exact way per unit of the factors that multiply an error
/// later: a product that rounds below 2⁻¹⁰²² errs by up to half the least subnormal number, 2⁻¹⁰⁷⁵, absolutely (a sum
/// of subnormal numbers is exact), and a coefficient of a composition of degree 50 passes fewer than 2²⁰ operations
/// (the products of two forms of degree 50 have 51² terms, summed over at most eleven rows), so at most 2⁻¹⁰⁵⁵ =
/// 2⁻¹⁰²² · 2⁻⁵² · 2¹⁹ before the factors of the later products, which can raise each error by their magnitudes; the
/// exact way multiplies it by a bound of their product ([`ExactParts::underflow`]). Follows from the format and
/// [`MOST_COMPOSED_DEGREE`].
const COMPOSED_UNDERFLOW: f64 = f64::MIN_POSITIVE * f64::EPSILON * (1u64 << 19) as f64;

/// A polynomial of the exact way in Bernstein form over s ∈ [0, 1], with what bounds its rounding: its coefficients
/// as computed (`value`), the coefficients of the same program run on the magnitudes of its inputs (`size`), and the
/// most roundings any term of a coefficient passes on its way from the inputs (`roundings`). Every operation of the
/// program is a sum or a product of inputs or of earlier results (or a quotient by a computed width), so each term of
/// a coefficient carries a factor Π (1 + δ)^(±1) of at most `roundings` roundings |δ| ≤ u = 2⁻⁵³, and the exact
/// coefficient lies within γ_K · Σ |terms| of the computed one, K = `roundings` (Higham, Lemma 3.1 and 3.3); the
/// magnitudes are such a program on numbers that are not negative, so Σ |terms| ≤ `size` / (1 − γ_K), and the bound
/// is γ_K / (1 − γ_K) · `size` ≤ 2 K u · `size` while K u ≤ 1/4.
///
/// Invariant: `value[..=degree]` and `size[..=degree]` are set, `degree` ≤ [`MOST_COMPOSED_DEGREE`], and every
/// coefficient lies as said within 2 · `roundings` · u · `size` of the exact one. Established by [`composed`],
/// [`product`] and the sums of [`PieceOnSurface::exact_bound`].
#[derive(Clone, Copy)]
struct Composed<P> {
    value: [P; COMPOSED_PLACES],
    size: [P; COMPOSED_PLACES],
    degree: usize,
    roundings: usize,
}

impl<P: VectorSpace> Composed<P> {
    /// The polynomial 0 of `degree`, without rounding.
    fn zero(degree: usize) -> Composed<P> {
        Composed {
            value: [P::ZERO; COMPOSED_PLACES],
            size: [P::ZERO; COMPOSED_PLACES],
            degree,
            roundings: 0,
        }
    }

    /// The polynomial with the exact coefficients `values` and their magnitudes `sizes`.
    fn exact(values: &[P], sizes: &[P]) -> Composed<P> {
        let mut c = Composed::zero(values.len() - 1);
        c.value[..values.len()].copy_from_slice(values);
        c.size[..sizes.len()].copy_from_slice(sizes);
        c
    }
}

/// The product of `f` and `g` in Bernstein form ([`bernstein_product`]): a term of coefficient k is w · fᵢ · gⱼ with
/// the weight w = binom(m, i) binom(n, j) / binom(m + n, k), whose numerator and denominator are exact (see
/// [`MOST_COMPOSED_DEGREE`]): one rounding for the quotient, two for the products, and one per sum of the at most
/// min(m, n) + 1 terms of the coefficient, on top of the roundings of fᵢ and of gⱼ. The sizes by the same product.
///
/// # Preconditions
/// The degrees sum to at most [`MOST_COMPOSED_DEGREE`].
fn product<P: VectorSpace>(f: &Composed<f64>, g: &Composed<P>) -> Composed<P> {
    let (m, n) = (f.degree, g.degree);
    let mut out = Composed::zero(m + n);
    bernstein_product(&f.value[..=m], &g.value[..=n], &mut out.value[..=m + n]);
    bernstein_product(&f.size[..=m], &g.size[..=n], &mut out.size[..=m + n]);
    out.roundings = f.roundings + g.roundings + 3 + m.min(n) + 1;
    out
}

/// The sum of `terms` coefficient by coefficient, in their order, each of the same degree: one rounding per sum on
/// top of the most of the terms.
///
/// # Preconditions
/// `terms` is not empty, all of one degree.
fn sum<P: VectorSpace>(terms: impl Iterator<Item = Composed<P>>) -> Composed<P> {
    let mut out: Option<Composed<P>> = None;
    for t in terms {
        out = Some(match out {
            None => t,
            Some(mut s) => {
                for k in 0..=s.degree {
                    s.value[k] = s.value[k] + t.value[k];
                    s.size[k] = s.size[k] + t.size[k];
                }
                s.roundings = s.roundings.max(t.roundings) + 1;
                s
            }
        });
    }
    out.expect("a sum of polynomials has terms")
}

/// The coefficients of W·E and of W of the exact way ([`PieceOnSurface::exact_bound`]) as composed from the inputs as
/// computed, and how far the rounding of those inputs moves them.
///
/// Invariant: at every s ∈ [0, 1] the exact W·E lies within `moved` of the polynomial composed of the inputs as
/// taken, whose coefficients [`Composed`] bounds, and the exact W within `weight_moved` of its own; a bound of the
/// values, not of the coefficients, which is what the bound of the exact way needs (the largest coefficient bounds the
/// values of the composition as taken). Established by [`PieceOnSurface::exact_deviation`].
struct ExactParts {
    deviation: Composed<Vec3>,
    weight: Option<Composed<f64>>,
    moved: UpperBound,
    weight_moved: UpperBound,
    /// What the subnormal numbers add to any coefficient of both: [`COMPOSED_UNDERFLOW`] times a bound of the product
    /// of the magnitudes of the factors that can multiply an error after it arises, at least 1 each: the binomials of
    /// the basis in u and in v, p and q factors of the local parameters t or 1 − t, a point of the patch, a weight
    /// and a point of the curve.
    underflow: UpperBound,
}

/// The coefficient `value` widened by its counted rounding, 2 · `roundings` · u · `size`, and by `underflow`, what
/// the subnormal numbers add ([`Composed`], [`ExactParts::underflow`]), rounded outward.
fn counted(value: f64, size: f64, roundings: usize, underflow: UpperBound) -> Range {
    let unit = UpperBound::new(roundings as f64 * f64::EPSILON);
    Range::around(value, (UpperBound::new(size) * unit + underflow).value())
}

/// The difference `a` − `b` coefficient by coefficient: one rounding on top of the more of the two, the sizes added.
///
/// # Preconditions
/// Both have the same degree.
fn difference<P: VectorSpace>(a: &Composed<P>, b: &Composed<P>) -> Composed<P> {
    assert_eq!(a.degree, b.degree, "a difference of polynomials of one degree");
    let mut out = Composed::zero(a.degree);
    for k in 0..=a.degree {
        out.value[k] = a.value[k] - b.value[k];
        out.size[k] = a.size[k] + b.size[k];
    }
    out.roundings = a.roundings.max(b.roundings) + 1;
    out
}

/// The largest difference of neighbouring values of the control net of `patch` along u (`along_u`) or v, times the
/// degree in that direction, rounded up: a bound of the derivative in that local parameter of the polynomial whose
/// coefficients `value` gives per index of the net ([`Patch::index`]), from the hodograph of its Bernstein form.
///
/// # Cost
/// One difference per pair of neighbours, (p + 1)(q + 1) at most; no allocation, `value` inlined.
fn net_slope(patch: &Patch, along_u: bool, value: impl Fn(usize) -> [f64; 3]) -> UpperBound {
    let (p, q) = patch.degrees();
    let (rows, columns, degree) = if along_u { (p, q + 1, p) } else { (p + 1, q, q) };
    let mut largest = UpperBound::ZERO;
    for i in 0..rows {
        for j in 0..columns {
            let (a, b) = if along_u {
                ((i + 1, j), (i, j))
            } else {
                ((i, j + 1), (i, j))
            };
            let (x, y) = (value(patch.index(a.0, a.1)), value(patch.index(b.0, b.1)));
            let d: [Range; 3] = std::array::from_fn(|c| Range::point(x[c]).minus(Range::point(y[c])));
            largest = largest.larger(UpperBound::length_over(d));
        }
    }
    largest * UpperBound::new(degree as f64)
}

/// The row i of `patch` along v composed with the piece: Σⱼ Hᵢⱼ Bⱼ(v̂(s)) with Hᵢⱼ = `point` of its index and the
/// Bernstein polynomials `basis` of v̂ ([`basis`]), one product and q sums on top of the basis, counted as in
/// [`Composed`].
///
/// # Cost
/// (q + 1)(5q + 1) products and sums of points; no allocation, `point` inlined.
fn row_along_v(patch: &Patch, basis: &[Composed<f64>], i: usize, point: impl Fn(usize) -> Vec3) -> Composed<Vec3> {
    let q = patch.degrees().1;
    let magnitudes = |x: Vec3| Vec3::new(x.x.abs(), x.y.abs(), x.z.abs());
    let mut out = Composed::zero(PIECE_DEGREE * q);
    for (j, b) in basis.iter().enumerate().take(q + 1) {
        let h = point(patch.index(i, j));
        for k in 0..=out.degree {
            out.value[k] = out.value[k] + h * b.value[k];
            out.size[k] = out.size[k] + magnitudes(h) * b.size[k];
        }
        out.roundings = out.roundings.max(b.roundings + 2);
    }
    out.roundings += q;
    out
}

/// The Bernstein polynomials Bᵢ(t(s)) = binom(d, i) · tⁱ · (1 − t)^(d − i), i = 0 … d, of the degree d = `degree`, of
/// the quintic t(s) with the Bézier points `t`, taken exactly (the local parameter of a patch along the piece, as
/// computed), each in Bernstein form of degree 5d: 1 − t with one rounding, the powers of both by products and the
/// binomial as a factor (one more rounding).
///
/// # Preconditions
/// 5 · `degree` ≤ [`MOST_COMPOSED_DEGREE`].
fn basis(t: [f64; PIECE_POINTS], degree: usize) -> [Composed<f64>; MOST_PATCH_DEGREE + 1] {
    let local = Composed::exact(&t, &t.map(f64::abs));
    let rest = Composed {
        roundings: 1,
        ..Composed::exact(&t.map(|t| 1.0 - t), &t.map(|t| 1.0 + t.abs()))
    };
    let one = Composed::exact(&[1.0], &[1.0]);
    let (mut powers, mut rests) = ([one; MOST_PATCH_DEGREE + 1], [one; MOST_PATCH_DEGREE + 1]);
    for k in 1..=degree {
        powers[k] = product(&powers[k - 1], &local);
        rests[k] = product(&rests[k - 1], &rest);
    }
    std::array::from_fn(|i| {
        if i > degree {
            return one;
        }
        let mut b = product(&powers[i], &rests[degree - i]);
        let factor = binomial(degree, i);
        for k in 0..=b.degree {
            b.value[k] *= factor;
            b.size[k] *= factor;
        }
        b.roundings += 1;
        b
    })
}

/// The largest degree of a patch in one direction that the exact way takes: ten, so that the basis of either
/// direction fits [`MOST_COMPOSED_DEGREE`]; the sum of both degrees is bounded by it as well.
const MOST_PATCH_DEGREE: usize = MOST_COMPOSED_DEGREE / PIECE_DEGREE;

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

/// The certified deviation of a [`PieceOnSurface`] from its surface, sup over s ∈ [0, 1] of |S(a(s)) − C(s)|, and the
/// way it was proven (see [`crate::piece_on_surface`]).
///
/// Invariant: `bound` bounds the deviation of the piece as given from the surface (as extracted where its piece is
/// exact, as evaluated at the ends of the piece otherwise); `way` says how. Established by
/// [`PieceOnSurface::deviation_on`].
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PieceDeviation {
    /// sup |S(a(s)) − C(s)| ≤ `bound`, in mm.
    pub bound: UpperBound,
    /// The way of the proof, with the terms of the remainder where it took that one.
    pub way: ProofWay,
}

/// How the deviation of a [`PieceOnSurface`] is proven.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ProofWay {
    /// The surface over the box of the piece is one polynomial or rational patch ([`SurfaceEval::exact_piece`]), so
    /// the deviation, times the weight of the patch along the piece, is a polynomial: bounded by its Bernstein
    /// coefficients, without a remainder.
    ///
    /// Taken wherever the surface has the patch, without the general way beside it. Its bound does not fall below
    /// its counted rounding, which scales with the control points of the whole patch, not with the piece: about
    /// 10⁻¹¹ mm on a patch of some millimetres. On pieces so short that the general way lies below that, the exact
    /// way lies above it, both certified. Decision: the smaller of both is not taken, because that would double the
    /// cost of every proof on a patch (12 to 33 µs for the general way against 14 for the exact one) to gain below
    /// 10⁻¹⁰ mm, four orders under the finest target of a caller ([`crate::FIT_ACCURACY`]), where no halving is
    /// decided; the proof has no target of its own to compute the general way only where it would.
    Exact,
    /// The remainder of the cubic Hermite interpolation of the deviation, the general way.
    Remainder(RemainderTerms),
}

/// The terms of the bound of the general way, ρ + M / 384 with M the smaller of M_S + M_C and the length of the
/// signed enclosure of E⁗ where there is one, each operation rounded up.
///
/// Invariant: every term bounds what it names for the piece as given and the surface as evaluated at its ends.
/// Established by [`PieceOnSurface::deviation_on`].
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RemainderTerms {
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
    /// The length of the signed enclosure of E⁗ over the piece in s, in mm, where the surface encloses its partial
    /// derivatives per coordinate ([`SurfaceEval::derivative_enclosures`]): (S ∘ a)⁗ and C⁗ subtracted as ranges
    /// before the length, so that they cancel where bounds of their lengths add. The bound takes the smaller of it and
    /// M_S + M_C.
    pub signed_fourth: Option<UpperBound>,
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

/// Why two curves are no piece of the data of a curve on a surface ([`PieceOnSurface::of_span`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum NotSpanData {
    /// The curve in space breaks the layout of quintic pieces joined C2.
    Curve(NotC2Quintics),
    /// The curve in the parameter plane breaks it.
    PCurve(NotC2Quintics),
    /// Both keep it, on other knots.
    OtherKnots,
}

impl PieceOnSurface {
    /// Whether the piece moves on `surface`: its points in the parameter plane are no point there by the rule of the
    /// region about a line ([`SurfaceEval::region_about_line`] is not [`NoRegion::Point`]), the precondition of
    /// [`PieceOnSurface::deviation_on`].
    ///
    /// # Preconditions
    /// Every Bézier point in the parameter plane is finite.
    ///
    /// # Cost
    /// One region about a line: where the box lies within the parameter resolution in one direction, a domain and the
    /// singular lines of the surface over it.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, PieceOnSurface, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let moving: [Vec2; 6] = std::array::from_fn(|i| Vec2::new(0.1 * i as f64, 0.2));
    /// let piece = |plane: [Vec2; 6]| PieceOnSurface { space: plane.map(|p| Vec3::new(p.x, p.y, 0.0)), plane };
    /// assert!(piece(moving).moves_on(&plane));
    /// assert!(!piece([Vec2::new(0.3, 0.2); 6]).moves_on(&plane));
    /// ```
    pub fn moves_on<S: SurfaceEval + ?Sized>(&self, surface: &S) -> bool {
        match surface.region_about_line(Box2::from_points(self.plane)) {
            Ok(_) | Err(NoRegion::BeyondDomain) => true,
            Err(NoRegion::Point) => false,
        }
    }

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
    /// Every Bézier point is finite; the piece moves on the surface ([`PieceOnSurface::moves_on`]), which the caller
    /// establishes: the check of the data of intersection curves counts a piece that does not as a point.
    ///
    /// # Errors
    /// [`NoProof::BeyondDomain`] where the box of the points in the parameter plane, widened to a width in both
    /// directions where it has none in one, to the side into the domain and not across a joint
    /// ([`SurfaceEval::region_about_line`]), does not lie wholly in the domain of the surface;
    /// [`NoProof::NoBound`] where the surface has no bounds of its higher derivatives over it; [`NoProof::Joint`]
    /// where those of the fourth order are not finite there.
    ///
    /// # Cost
    /// Two evaluations of the surface up to the second order, at the ends, and no other; one domain and one call of
    /// [`SurfaceEval::higher_derivative_bounds`] and one of [`SurfaceEval::derivative_enclosures`] over the box (or of
    /// [`SurfaceEval::exact_piece`] and the composition of the exact way, see [`ProofWay::Exact`]); the hodographs of
    /// both pieces on ranges once, O(degree²) operations each, and the chain rule, some 200 operations, on ranges once
    /// more where the surface has enclosures (2 to 3 µs; on a cylinder 6.3 µs in all against 3.1 without, of which
    /// 0.9 µs its enclosures). No allocation here; what the surface allocates for its bounds it allocates.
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
        let region = self.region_on(surface)?;
        if let Some(bound) = surface
            .exact_piece(region)
            .and_then(|(patch, reach)| self.exact_bound(&patch, reach))
        {
            return Ok(PieceDeviation {
                bound,
                way: ProofWay::Exact,
            });
        }
        self.remainder_over(surface, region)
    }

    /// The piece of the data of a curve on a surface over the knot interval `span`: the Bézier points of `curve` in
    /// space and of `pcurve` in the parameter plane of the surface over that interval, as the data of a traced
    /// intersection hold a piece between two of its nodes ([`crate::Nurbs::from_c2_quintics`]): both in the layout of
    /// quintic pieces joined C2 ([`crate::Nurbs::c2_quintic_layout`]), on one knot vector. The same piece is what a
    /// proof of the data of an edge asks for, whoever made them.
    ///
    /// The Bézier points are those extracted from the control points (de Boor's scheme, [`crate::Nurbs`]), with its
    /// rounding (some units in the last place of the coordinates): [`PieceOnSurface::deviation_on`] bounds the
    /// deviation of the piece as extracted, and whoever measures the curves by their B-splines adds that rounding.
    ///
    /// # Preconditions
    /// `span` is the index of a knot interval of positive width of `curve` ([`crate::KnotVector::intervals`]).
    ///
    /// # Errors
    /// [`NotSpanData`] where the two curves are no such data: the rule of the layout a curve breaks, or other knots.
    /// A reason of the curves, not of the interval: every interval of them gives it.
    ///
    /// # Cost
    /// The check of the layout, O(knots); one extraction of each curve over the interval, O(degree²), kept by the
    /// curves after the first.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Coefficients, NurbsCurve, NurbsCurve2, PieceOnSurface, hermite_points};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // Two quintic pieces of a straight line on the plane z = 0, joined C2 at t = 1, as the data of a branch.
    /// let at = |t: f64| [Vec3::new(t, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO];
    /// let flat = |t: f64| [Vec2::new(t, 0.0), Vec2::new(1.0, 0.0), Vec2::ZERO];
    /// let space: Vec<Coefficients<Vec3>> =
    ///     vec![hermite_points(1.0, at(0.0), at(1.0)), hermite_points(1.0, at(1.0), at(2.0))];
    /// let plane: Vec<Coefficients<Vec2>> =
    ///     vec![hermite_points(1.0, flat(0.0), flat(1.0)), hermite_points(1.0, flat(1.0), flat(2.0))];
    /// let curve = NurbsCurve::from_c2_quintics(&[0.0, 1.0, 2.0], &space, None).expect("regular");
    /// let pcurve = NurbsCurve2::from_c2_quintics(&[0.0, 1.0, 2.0], &plane, None).expect("regular");
    /// let pcurve = pcurve.on_knots(curve.knots());
    /// let (span, _, _) = curve.knots().intervals().nth(1).expect("two intervals");
    /// let piece = PieceOnSurface::of_span(&curve, &pcurve, span).expect("the data of a branch");
    /// assert!((piece.space[0].x - 1.0).abs() < 1e-15 && (piece.plane[5].x - 2.0).abs() < 1e-15);
    /// ```
    pub fn of_span(curve: &NurbsCurve, pcurve: &NurbsCurve2, span: usize) -> Result<PieceOnSurface, NotSpanData> {
        let knots = curve.knots();
        let (a, b) = (knots.knot(span as isize), knots.knot(span as isize + 1));
        assert!(
            compare_exact(
                a,
                b,
                "the ends of a knot interval, ascending by the invariant of the knots"
            ) == Ordering::Less,
            "a piece of the data spans a knot interval of positive width, got [{a}, {b}] at {span}"
        );
        curve.c2_quintic_layout().map_err(NotSpanData::Curve)?;
        pcurve.c2_quintic_layout().map_err(NotSpanData::PCurve)?;
        if **knots != **pcurve.knots() {
            return Err(NotSpanData::OtherKnots);
        }
        let (space, plane) = (curve.extracted(span), pcurve.extracted(span));
        Ok(PieceOnSurface {
            space: std::array::from_fn(|i| space.points[i]),
            plane: std::array::from_fn(|i| plane.points[i]),
        })
    }

    /// The bound of the general way alone, the remainder of the cubic Hermite interpolation, also where the surface has
    /// an exact piece: the reference the exact way is tested against. As [`PieceOnSurface::deviation_on`] otherwise.
    #[cfg(test)]
    pub(crate) fn remainder_on<S: SurfaceEval + ?Sized>(&self, surface: &S) -> Result<PieceDeviation, NoProof> {
        let region = self.region_on(surface)?;
        self.remainder_over(surface, region)
    }

    /// The box of the points in the parameter plane, widened across to one side where it lies within the parameter
    /// resolution in one direction ([`SurfaceEval::region_about_line`]): the region over which the surface is asked;
    /// [`NoProof::BeyondDomain`] where it does not lie wholly in the domain of the surface or the line has no room in
    /// it.
    ///
    /// # Preconditions
    /// Those of [`PieceOnSurface::deviation_on`].
    fn region_on<S: SurfaceEval + ?Sized>(&self, surface: &S) -> Result<Box2, NoProof> {
        assert!(
            self.space.iter().all(|p| p.is_finite()) && self.plane.iter().all(|p| p.is_finite()),
            "the Bézier points of a piece on a surface are finite, got {self:?}"
        );
        let points = Box2::from_points(self.plane);
        let region = match surface.region_about_line(points) {
            Ok(region) => region,
            Err(NoRegion::BeyondDomain) => return Err(NoProof::BeyondDomain),
            Err(NoRegion::Point) => panic!(
                "a piece on a surface moves on it (the precondition, `moves_on`), got its points in the parameter \
                 plane within the parameter resolution about {:?}",
                self.plane[0]
            ),
        };
        if !surface.domain(region).is_whole(region) {
            return Err(NoProof::BeyondDomain);
        }
        Ok(region)
    }

    /// The general way over `region` (see the module): ρ + M / 384, M the smaller of M_S + M_C and the length of the
    /// signed enclosure of E⁗ where the surface encloses its partial derivatives.
    ///
    /// # Errors
    /// [`NoProof::NoBound`] and [`NoProof::Joint`] as for [`PieceOnSurface::deviation_on`].
    ///
    /// # Cost
    /// The bounds of the surface over `region`, its enclosures once where it has them (taken for the bounds and for
    /// the signs alike, as [`SurfaceEval::tight_higher_derivative_bounds`] narrows them), two evaluations to the second
    /// order.
    fn remainder_over<S: SurfaceEval + ?Sized>(&self, surface: &S, region: Box2) -> Result<PieceDeviation, NoProof> {
        let cheap = surface.higher_derivative_bounds(region).ok_or(NoProof::NoBound)?;
        // A joint is decided by the bounds, before any enclosure narrows them: an enclosure is empty where a third
        // derivative may jump, and the bounds say so by ∞ whatever an enclosure would give.
        if !cheap.third.iter().chain(&cheap.fourth).all(|b| b.is_finite()) {
            return Err(NoProof::Joint);
        }
        let enclosures = surface.derivative_enclosures(region);
        let bounds = enclosures.as_ref().map_or(cheap, |e| e.narrow(cheap));
        let (first, last) = (self.plane[0], self.plane[PIECE_DEGREE]);
        let ends = [
            surface.derivatives(first.x, first.y, 2),
            surface.derivatives(last.x, last.y, 2),
        ];
        let rho = self.end_interpolation(&ends);
        // The hodographs of both pieces once, for the bounds of the lengths and for the signs.
        let rates = self.plane_ranges();
        let space = self.space_fourth_coefficients();
        let surface_fourth = self.surface_fourth(region, bounds.third, bounds.fourth, &ends, &rates);
        let curve_fourth = space
            .iter()
            .fold(UpperBound::ZERO, |l, c| l.larger(UpperBound::length_over(*c)));
        let curve = std::array::from_fn(|d| space[0][d].union(space[1][d]));
        let signed_fourth = enclosures.map(|e| UpperBound::length_over(self.signed_fourth(&e, &rates, curve)));
        // Both bound |E⁗|; the smaller holds.
        let fourth = signed_fourth.map_or(surface_fourth + curve_fourth, |signed| {
            signed.smaller(surface_fourth + curve_fourth)
        });
        Ok(PieceDeviation {
            bound: rho + fourth.over(LowerBound::new(HERMITE_REMAINDER_DIVISOR)),
            way: ProofWay::Remainder(RemainderTerms {
                ends: rho,
                surface_fourth,
                curve_fourth,
                signed_fourth,
            }),
        })
    }

    /// An enclosure of E⁗ = (S ∘ a)⁗ − C⁗ over the piece in s, per coordinate, with signs: (S ∘ a)⁗ by the rule of Faà
    /// di Bruno, D⁴S[a′⁴] + 6 D³S[a′, a′, a″] + 3 D²S[a″, a″] + 4 D²S[a′, a‴] + DS[a⁗], each form expanded over the
    /// choices of the coordinate u or v of each vector as with bounds ([`composed_surface_bounds`]), but on ranges: the
    /// partial derivatives over the box from `enclosures`, the derivatives of a per coordinate as the hulls of the
    /// coefficients of its hodographs, `rates` ([`PieceOnSurface::plane_ranges`]); then `curve` ∋ C⁗, the hull of the
    /// coefficients of the fourth hodograph of the curve in space, subtracted coordinate by coordinate before any
    /// length is taken. So the
    /// two cancel up to their variation over the piece, where bounds of their lengths add; every operation rounded
    /// outward.
    ///
    /// The rule is gathered by partial derivative: (S ∘ a)⁗ = Σ ∂uⁱ ∂vʲ S · Fᵢⱼ with Fᵢⱼ the sum of the products of the
    /// rates of a that the terms put on it, a range of numbers; then one product of ranges per partial and coordinate.
    /// The sums of the factors come first, which on ranges is never wider than a product per term (A·p + B·p ⊇
    /// (A + B)·p) and takes fewer products.
    ///
    /// # Cost
    /// Some 25 products for the factors, from the powers of the rates, and 42 products and sums for the 14 partial
    /// derivatives in three coordinates; no allocation.
    fn signed_fourth(
        &self,
        enclosures: &DerivativeEnclosures,
        rates: &[[Range; 2]; ORDERS - 1],
        curve: [Range; 3],
    ) -> [Range; 3] {
        let [g1, g2, g3, g4] = *rates;
        // F[i][j], the factor of ∂uⁱ ∂vʲ S.
        let mut factors = [[Range::point(0.0); ORDERS]; ORDERS];
        // A form Dᵐ S on groups of equal vectors, (rates, count), times `weight`: per group the choices counted by k,
        // the number of u in it, with the multiplicity C(count, k) and the powers of the two rates computed once.
        let mut add = |groups: &[([Range; 2], usize)], weight: f64| {
            let powers = |rate: Range, count: usize| {
                let mut p = [Range::point(1.0); ORDERS];
                for k in 1..=count {
                    p[k] = p[k - 1].times(rate);
                }
                p
            };
            let m: usize = groups.iter().map(|(_, count)| count).sum();
            let choices: usize = groups.iter().map(|(_, count)| count + 1).product();
            let mut table = [[[Range::point(1.0); ORDERS]; 2]; 2];
            for (g, (rate, count)) in groups.iter().enumerate() {
                table[g] = [powers(rate[0], *count), powers(rate[1], *count)];
            }
            for choice in 0..choices {
                let (mut factor, mut us, mut rest) = (Range::point(weight), 0, choice);
                for (g, (_, count)) in groups.iter().enumerate() {
                    let k = rest % (count + 1);
                    rest /= count + 1;
                    let product = table[g][0][k].times(table[g][1][count - k]);
                    factor = factor.times(product).scaled(binomial(*count, k));
                    us += k;
                }
                factors[us][m - us] = factors[us][m - us].plus(factor);
            }
        };
        add(&[(g1, 4)], 1.0);
        add(&[(g1, 2), (g2, 1)], 6.0);
        add(&[(g2, 2)], 3.0);
        add(&[(g1, 1), (g3, 1)], 4.0);
        add(&[(g4, 1)], 1.0);
        std::array::from_fn(|c| {
            (1..ORDERS)
                .flat_map(|order| (0..=order).map(move |i| (i, order - i)))
                .fold(Range::point(0.0), |sum, (i, j)| {
                    sum.plus(enclosures.at(i, j)[c].times(factors[i][j]))
                })
                .minus(curve[c])
        })
    }

    /// The ranges of u⁽ᵏ⁾ and v⁽ᵏ⁾ of the curve in the parameter plane over s ∈ [0, 1] for k = 1 … 4 (entry k − 1),
    /// with signs: per coordinate the hull of the coefficients of its k-th hodograph on ranges
    /// ([`derivative_coefficient_ranges`]), which holds the derivative as their convex combination, rounded outward.
    fn plane_ranges(&self) -> [[Range; 2]; ORDERS - 1] {
        let points = self.plane.map(|p| [Range::point(p.x), Range::point(p.y)]);
        let mut ranges = [[Range::point(0.0); 2]; ORDERS - 1];
        derivative_coefficient_ranges::<2, ORDERS>(&points, UNIT, UNIT, |k, coefficients| {
            if k == 0 {
                return;
            }
            ranges[k - 1] = std::array::from_fn(|d| {
                coefficients[1..]
                    .iter()
                    .fold(coefficients[0][d], |hull, c| hull.union(c[d]))
            });
        });
        ranges
    }

    /// The ranges of the coordinates of the two coefficients of the fourth hodograph of the Bézier points in space
    /// ([`derivative_coefficient_ranges`]): C⁗ over the piece in s is their convex combination; the larger of their
    /// lengths bounds |C⁗|, their hull holds it per coordinate with signs.
    fn space_fourth_coefficients(&self) -> [[Range; 3]; 2] {
        let points = self.space.map(Range::coordinates_of);
        let mut fourth = [[Range::point(0.0); 3]; 2];
        derivative_coefficient_ranges::<3, ORDERS>(&points, UNIT, UNIT, |k, coefficients| {
            if k == ORDERS - 1 {
                fourth = [coefficients[0], coefficients[1]];
            }
        });
        fourth
    }

    /// The bound of the exact way over the patch `patch` of the surface, which lies within `reach` of the surface
    /// ([`SurfaceEval::exact_piece`]). With û, v̂ the local parameters of the patch along the piece, quintics in s, the
    /// patch along the piece is N(s) / W(s) with N = Σᵢ Bᵢ(û) Σⱼ Hᵢⱼ Bⱼ(v̂) over the homogeneous points and W the
    /// same over the weights (W = 1 where it is not rational): polynomials of degree n = 5 (p + q) in Bernstein form
    /// ([`basis`], [`product`]). Then W·E = N − W·C is a polynomial of degree n + 5 (n where W = 1, with C raised to
    /// it), and |E| ≤ max |coefficient of W·E| / min coefficient of W by the convex hull, plus `reach`.
    ///
    /// Rounding: the composition runs in doubles with the magnitudes of its terms, its roundings counted at the formula
    /// ([`Composed`]); its inputs are taken as computed, and what their rounding moves is added once: the points
    /// moved by the first point of the curve (W·E does not change, Σ Bᵢ Bⱼ = 1), so that the magnitudes are those of
    /// the piece and not of its place in the model space, moved on ranges, each within the reach of its range of the
    /// point taken; and the local parameters (x − lo) / (hi − lo) on ranges, taken at their middles, whose distance
    /// from the exact ones moves W·E by at most the derivative of the patch in its local parameter times it ([`ExactParts`]).
    ///
    /// Decision: the composition in doubles with its rounding counted, not on ranges: on ranges a bicubic patch took
    /// some 4 300 products of ranges, about 350 µs per piece, fifteen times the general way; counted, it costs two
    /// products of doubles per term. The tests check the count against the composition on ranges.
    ///
    /// # Cost
    /// O(n²) operations per coordinate, about 3 000 terms for a bicubic patch, each twice; no allocation (some 40 KB
    /// on the stack).
    fn exact_bound(&self, patch: &Patch, reach: UpperBound) -> Option<UpperBound> {
        let parts = self.exact_deviation(patch)?;
        let largest = (0..=parts.deviation.degree).fold(UpperBound::ZERO, |l, k| {
            let (value, size) = (parts.deviation.value[k], parts.deviation.size[k]);
            let c = |x: f64, s: f64| counted(x, s, parts.deviation.roundings, parts.underflow);
            l.larger(UpperBound::length_over([
                c(value.x, size.x),
                c(value.y, size.y),
                c(value.z, size.z),
            ]))
        }) + parts.moved;
        let least_weight = match parts.weight {
            None => LowerBound::new(1.0),
            Some(w) => {
                let least = (0..=w.degree).fold(f64::INFINITY, |l, k| {
                    smaller_exact(
                        l,
                        counted(w.value[k], w.size[k], w.roundings, parts.underflow).lo(),
                        "lower ends of the coefficients of the weight, the least of which bounds it; a tie changes \
                         nothing",
                    )
                });
                let least = LowerBound::new(least).minus(parts.weight_moved);
                if !least.exceeds(UpperBound::ZERO) {
                    return None;
                }
                least
            }
        };
        Some(largest.over(least_weight) + reach)
    }

    /// The coefficients of W·E and of W of [`PieceOnSurface::exact_bound`] with their rounding, and what the rounding
    /// of the inputs moves them by ([`ExactParts`]). Empty where the degree exceeds [`MOST_COMPOSED_DEGREE`].
    fn exact_deviation(&self, patch: &Patch) -> Option<ExactParts> {
        let (p, q) = patch.degrees();
        let n = PIECE_DEGREE * (p + q);
        let rational = patch.is_rational();
        let degree = if rational { n + PIECE_DEGREE } else { n };
        if degree > MOST_COMPOSED_DEGREE || n < PIECE_DEGREE {
            return None;
        }
        let r = patch.region();
        // The local parameters on ranges, taken at their middles, and the largest reach of a range from its middle.
        let local = |k: usize, lo: f64, hi: f64| -> ([f64; PIECE_POINTS], UpperBound) {
            let width = Range::point(hi).minus(Range::point(lo));
            let ranges = self
                .plane
                .map(|a| Range::point(a.component(k)).minus(Range::point(lo)).over(width));
            let middles = ranges.map(Range::middle);
            let off = (0..PIECE_POINTS).fold(UpperBound::ZERO, |l, i| l.larger(ranges[i].reach_from(middles[i])));
            (middles, off)
        };
        let ((tu, off_u), (tv, off_v)) = (local(0, r.min.x, r.max.x), local(1, r.min.y, r.max.y));
        let (u, v) = (basis(tu, p), basis(tv, q));
        // The points moved by the first point of the curve, homogeneous: H − w·o, on ranges, at their middles.
        let origin = Range::coordinates_of(self.space[0]);
        let mut moved_by = UpperBound::ZERO;
        let mut points = [Vec3::ZERO; PATCH_CAPACITY];
        for i in 0..=p {
            for j in 0..=q {
                let at = patch.index(i, j);
                let w = Range::point(patch.weights[at]);
                let h = Range::coordinates_of(patch.points[at]);
                let moved: [Range; 3] = std::array::from_fn(|c| h[c].minus(w.times(origin[c])));
                points[at] = Vec3::new(moved[0].middle(), moved[1].middle(), moved[2].middle());
                moved_by = moved_by.larger(Range::reach_of_coordinates(moved, points[at]));
            }
        }
        let mut curve = [Vec3::ZERO; PIECE_POINTS];
        let mut curve_moved_by = UpperBound::ZERO;
        for (slot, c) in curve.iter_mut().zip(self.space) {
            let moved: [Range; 3] = std::array::from_fn(|k| Range::point(c.component(k)).minus(origin[k]));
            *slot = Vec3::new(moved[0].middle(), moved[1].middle(), moved[2].middle());
            curve_moved_by = curve_moved_by.larger(Range::reach_of_coordinates(moved, *slot));
        }
        let point = |at: usize| [points[at].x, points[at].y, points[at].z];
        let weight_of = |at: usize| [patch.weights[at], 0.0, 0.0];
        let weight_moved = net_slope(patch, true, weight_of) * off_u + net_slope(patch, false, weight_of) * off_v;
        let farthest = curve
            .iter()
            .fold(UpperBound::ZERO, |l, c| l.larger(UpperBound::length(*c)))
            + curve_moved_by;
        let largest_weight = (0..=p)
            .flat_map(|i| (0..=q).map(move |j| (i, j)))
            .fold(UpperBound::ZERO, |l, (i, j)| {
                l.larger(UpperBound::new(patch.weights[patch.index(i, j)]))
            });
        // W·E = N − W·C moves with t by the derivatives of N and of W times C.
        let local_moved = (net_slope(patch, true, point) + net_slope(patch, true, weight_of) * farthest) * off_u
            + (net_slope(patch, false, point) + net_slope(patch, false, weight_of) * farthest) * off_v;
        let magnitudes = |x: Vec3| Vec3::new(x.x.abs(), x.y.abs(), x.z.abs());
        let numerator = sum((0..=p).map(|i| product(&u[i], &row_along_v(patch, &v, i, |at| points[at]))));
        let moved_curve = Composed::exact(&curve, &curve.map(magnitudes));
        let (deviation, weight) = if rational {
            let weights = sum((0..=p).map(|i| {
                product(
                    &u[i],
                    &row_along_v(patch, &v, i, |at| Vec3::new(patch.weights[at], 0.0, 0.0)),
                )
            }));
            let weight = Composed {
                value: weights.value.map(|w| w.x),
                size: weights.size.map(|w| w.x),
                degree: weights.degree,
                roundings: weights.roundings,
            };
            let ones = Composed::exact(&[1.0; PIECE_POINTS], &[1.0; PIECE_POINTS]);
            let raised = product(&ones, &numerator);
            (difference(&raised, &product(&weight, &moved_curve)), Some(weight))
        } else {
            let ones = [1.0; COMPOSED_PLACES];
            let raised = product(
                &Composed::exact(&ones[..=n - PIECE_DEGREE], &ones[..=n - PIECE_DEGREE]),
                &moved_curve,
            );
            (difference(&numerator, &raised), None)
        };
        // The factors that can multiply an error of a product after it arises, each at least 1: the binomials of the
        // basis, the local parameters and their complements, a point of the patch, a weight, a point of the curve.
        let at_least_one = |l: UpperBound, x: f64| l.larger(UpperBound::new(x.abs()));
        let local_factor = |t: &[f64; PIECE_POINTS]| {
            t.iter().fold(UpperBound::new(1.0), |l, &t| {
                l.larger(UpperBound::new(t.abs())).larger(UpperBound::new(
                    Range::point(1.0).minus(Range::point(t)).largest_magnitude(),
                ))
            })
        };
        let power = |b: UpperBound, k: usize| (0..k).fold(UpperBound::new(1.0), |l, _| l * b);
        let largest_point =
            (0..=p)
                .flat_map(|i| (0..=q).map(move |j| (i, j)))
                .fold(UpperBound::new(1.0), |l, (i, j)| {
                    let h = points[patch.index(i, j)];
                    at_least_one(at_least_one(at_least_one(l, h.x), h.y), h.z)
                });
        let largest_curve = curve.iter().fold(UpperBound::new(1.0), |l, c| {
            at_least_one(at_least_one(at_least_one(l, c.x), c.y), c.z)
        });
        let amplification = UpperBound::new(binomial(p, p / 2) * binomial(q, q / 2))
            * power(local_factor(&tu), p)
            * power(local_factor(&tv), q)
            * largest_point
            * largest_weight.larger(UpperBound::new(1.0))
            * largest_curve;
        Some(ExactParts {
            deviation,
            weight,
            moved: moved_by + largest_weight * curve_moved_by + local_moved,
            weight_moved: if rational { weight_moved } else { UpperBound::ZERO },
            underflow: UpperBound::new(COMPOSED_UNDERFLOW) * amplification,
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
    /// and the derivatives of a per coordinate as the largest magnitudes of the ranges `rates` of its hodographs
    /// ([`PieceOnSurface::plane_ranges`]).
    fn surface_fourth(
        &self,
        region: Box2,
        third: [UpperBound; 4],
        fourth: [UpperBound; 5],
        ends: &[SurfaceDerivatives; 2],
        rates: &[[Range; 2]; ORDERS - 1],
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
        let rates = rates.map(|[u, v]| Vec2::new(u.largest_magnitude(), v.largest_magnitude()));
        let [.., of_fourth_order] = composed_surface_bounds(partials, rates);
        of_fourth_order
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

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::{JetScalar, Vec2, bernstein_product_of};

    use super::*;
    use crate::approximation_tests::{rational_quarter, wave};
    use crate::test_support::Dd;
    use crate::{Frame, Plane, Surface};

    /// The product of two Bernstein forms in the arithmetic `S` ([`bernstein_product_of`]).
    fn times<S: JetScalar>(f: &[S], g: &[S]) -> Vec<S> {
        let mut out = vec![S::constant(0.0); f.len() + g.len() - 1];
        bernstein_product_of(f, g, &mut out);
        out
    }

    /// The basis of [`basis`] in the arithmetic `S`: Bᵢ(t(s)) with t = (x − lo) / (hi − lo) itself, not as computed.
    fn basis_in<S: JetScalar>(x: [f64; PIECE_POINTS], (lo, hi): (f64, f64), degree: usize) -> Vec<Vec<S>> {
        let width = S::constant(hi).minus(S::constant(lo));
        let t: Vec<S> = x
            .iter()
            .map(|&x| S::constant(x).minus(S::constant(lo)).over(width))
            .collect();
        let rest: Vec<S> = t.iter().map(|&t| S::constant(1.0).minus(t)).collect();
        let power = |f: &[S], k: usize| (0..k).fold(vec![S::constant(1.0)], |p, _| times(&p, f));
        (0..=degree)
            .map(|i| {
                times(&power(&t, i), &power(&rest, degree - i))
                    .into_iter()
                    .map(|c| c.scaled(binomial(degree, i)))
                    .collect()
            })
            .collect()
    }

    /// The coefficients of W·E and of W of [`PieceOnSurface::exact_deviation`] in the arithmetic `S`, from the inputs
    /// themselves (not moved, the local parameters not taken as computed): the reference its counted rounding is
    /// checked against, on ranges rounded outward or in double-double arithmetic.
    fn deviation_in<S: JetScalar>(piece: &PieceOnSurface, patch: &Patch) -> (Vec<[S; 3]>, Vec<S>) {
        let (p, q) = patch.degrees();
        let r = patch.region();
        let u: Vec<Vec<S>> = basis_in(piece.plane.map(|a| a.x), (r.min.x, r.max.x), p);
        let v: Vec<Vec<S>> = basis_in(piece.plane.map(|a| a.y), (r.min.y, r.max.y), q);
        // Coordinate 3 is the weight.
        let along = |c: usize| -> Vec<S> {
            let mut sum: Option<Vec<S>> = None;
            for (i, ui) in u.iter().enumerate() {
                let row: Vec<S> = (0..v[0].len())
                    .map(|k| {
                        (0..=q).fold(S::constant(0.0), |s, j| {
                            let at = patch.index(i, j);
                            let h = if c < 3 {
                                patch.points[at].component(c)
                            } else {
                                patch.weights[at]
                            };
                            s.plus(v[j][k].times(S::constant(h)))
                        })
                    })
                    .collect();
                let term = times(ui, &row);
                sum = Some(match sum {
                    None => term,
                    Some(s) => s.iter().zip(&term).map(|(a, b)| a.plus(*b)).collect(),
                });
            }
            sum.expect("a patch has rows")
        };
        let weight = along(3);
        let curve = |c: usize| -> Vec<S> { piece.space.iter().map(|x| S::constant(x.component(c))).collect() };
        let ones = |d: usize| vec![S::constant(1.0); d + 1];
        let n = PIECE_DEGREE * (p + q);
        let coordinates: Vec<Vec<S>> = (0..3)
            .map(|c| {
                let (raised, subtracted) = if patch.is_rational() {
                    (times(&along(c), &ones(PIECE_DEGREE)), times(&weight, &curve(c)))
                } else {
                    (along(c), times(&curve(c), &ones(n - PIECE_DEGREE)))
                };
                raised.iter().zip(&subtracted).map(|(a, b)| a.minus(*b)).collect()
            })
            .collect();
        let deviation = (0..coordinates[0].len())
            .map(|k| [coordinates[0][k], coordinates[1][k], coordinates[2][k]])
            .collect();
        (deviation, weight)
    }

    /// The cases of the tests of the rounding: a bicubic NURBS patch, a rational one and a plane, each with a piece
    /// that turns across it, its curve in space moved off the surface, and a piece of the plane far from the origin.
    fn rounding_cases() -> Vec<(Surface, PieceOnSurface, Patch)> {
        let frame = Frame::new(Vec3::new(3.0, -1.0, 2.0), Vec3::new(0.3, 0.2, 1.0), Vec3::X).expect("a frame");
        let far = Frame::new(Vec3::new(4e5, 4e5, 4e5), Vec3::new(0.3, 0.2, 1.0), Vec3::X).expect("a frame");
        let plane: [Vec2; PIECE_POINTS] = std::array::from_fn(|i| {
            let s = i as f64 / PIECE_DEGREE as f64;
            Vec2::new(0.1 + 0.3 * s, 0.1 + 0.2 * s + 0.15 * s * (1.0 - s))
        });
        [
            Surface::Nurbs(Arc::new(wave())),
            Surface::Nurbs(Arc::new(rational_quarter())),
            Surface::Plane(Plane::new(frame)),
            Surface::Plane(Plane::new(far)),
        ]
        .into_iter()
        .map(|s| {
            let space = plane.map(|a| s.eval(a.x, a.y) + Vec3::new(1e-4, -2e-4, 3e-4));
            let (patch, _) = s
                .exact_piece(Box2::from_points(plane))
                .expect("one piece of the surface");
            (s, PieceOnSurface { space, plane }, patch)
        })
        .collect()
    }

    /// The counted claim of a coefficient of [`PieceOnSurface::exact_deviation`]: its rounding (2 K u times its size and
    /// the subnormal numbers) and what the rounding of the inputs moves it.
    fn claim(size: f64, roundings: usize, moved: UpperBound) -> f64 {
        size * roundings as f64 * f64::EPSILON + COMPOSED_UNDERFLOW + moved.value()
    }

    /// The counted rounding of the exact way meets the composition on ranges, coefficient by coefficient. The range
    /// holds the exact coefficient, and so does the computed one widened by its claim ([`claim`]): the two must meet.
    /// (The range itself is wider than the rounding, interval arithmetic overestimates, so it cannot be asked to lie
    /// within the claim; the comparison with double-double arithmetic below can.)
    #[test]
    fn the_counted_rounding_of_the_exact_way_meets_the_composition_on_ranges() {
        for (s, piece, patch) in rounding_cases() {
            let parts = piece.exact_deviation(&patch).expect("a degree within the capacity");
            let (on_ranges, weight_on_ranges) = deviation_in::<Range>(&piece, &patch);
            assert_eq!(parts.deviation.degree + 1, on_ranges.len(), "{s}");
            for (k, exact) in on_ranges.iter().enumerate() {
                for (c, range) in exact.iter().enumerate() {
                    let (value, size) = (
                        parts.deviation.value[k].component(c),
                        parts.deviation.size[k].component(c),
                    );
                    let allowed = claim(size, parts.deviation.roundings, parts.moved);
                    assert!(
                        range.distance_to(value) <= allowed,
                        "{s}, coefficient {k}, coordinate {c}: {range:?} against {value} ± {allowed}"
                    );
                }
            }
            if let Some(w) = parts.weight {
                for (k, exact) in weight_on_ranges.iter().enumerate() {
                    let allowed = claim(w.size[k], w.roundings, parts.weight_moved);
                    assert!(exact.distance_to(w.value[k]) <= allowed, "{s}, weight {k}");
                }
            }
        }
    }

    /// The counted rounding of the exact way holds the composition in double-double arithmetic (about 106 bits, whose
    /// own error lies far below the rounding counted), coefficient by coefficient: the error of every computed
    /// coefficient lies within its claim ([`claim`]). The claim is a worst case over the terms, K roundings each at
    /// the largest size, and the true error a sum of errors of mixed signs: printed with `--nocapture`, the worst
    /// coefficient reaches about a thousandth of its claim, so this test finds a count far too low, not one too low by
    /// a small factor; that one the count of the paths finds ([`roundings_along_the_program`]).
    #[test]
    fn the_counted_rounding_of_the_exact_way_holds_the_composition_in_double_double() {
        for (s, piece, patch) in rounding_cases() {
            let parts = piece.exact_deviation(&patch).expect("a degree within the capacity");
            let (reference, weight_reference) = deviation_in::<Dd>(&piece, &patch);
            let mut largest_share = 0.0_f64;
            for (k, exact) in reference.iter().enumerate() {
                for (c, dd) in exact.iter().enumerate() {
                    let value = parts.deviation.value[k].component(c);
                    let error = ((value - dd.hi) - dd.lo).abs();
                    let allowed = claim(
                        parts.deviation.size[k].component(c),
                        parts.deviation.roundings,
                        parts.moved,
                    );
                    assert!(
                        error <= allowed,
                        "{s}, coefficient {k}, coordinate {c}: error {error} beyond {allowed}"
                    );
                    largest_share = largest_share.max(error / allowed);
                }
            }
            if let Some(w) = parts.weight {
                for (k, dd) in weight_reference.iter().enumerate() {
                    let error = ((w.value[k] - dd.hi) - dd.lo).abs();
                    assert!(
                        error <= claim(w.size[k], w.roundings, parts.weight_moved),
                        "{s}, weight {k}"
                    );
                }
            }
            println!("{s}: the worst coefficient reaches {largest_share:.4} of its claim");
        }
    }

    /// The roundings of the coefficients of a product of Bernstein forms with the roundings `f` and `g` per
    /// coefficient, counted along the program of [`bernstein_product`]: a term of coefficient k passes those of fᵢ
    /// and gⱼ, the quotient of the weight and two products, and every sum into coefficient k after it, at most as many
    /// as the terms of k.
    fn product_paths(f: &[usize], g: &[usize]) -> Vec<usize> {
        let mut out = vec![0; f.len() + g.len() - 1];
        let mut terms = vec![0; out.len()];
        for (i, a) in f.iter().enumerate() {
            for (j, b) in g.iter().enumerate() {
                out[i + j] = out[i + j].max(a + b + 3);
                terms[i + j] += 1;
            }
        }
        out.iter().zip(&terms).map(|(o, t)| o + t).collect()
    }

    /// The roundings of every coefficient of W·E and of W along the program of [`PieceOnSurface::exact_deviation`] for
    /// a patch of the degrees (`p`, `q`), counted coefficient by coefficient in the order of its operations,
    /// independently of the bookkeeping of [`Composed`]: the local parameters as inputs, 1 − t one rounding, the
    /// powers and the basis by products and a factor, a row by products with the points and q + 1 sums, the numerator
    /// by products and their sums in order, the curve raised, and the difference.
    fn roundings_along_the_program(p: usize, q: usize, rational: bool) -> (usize, usize) {
        let basis = |d: usize| -> Vec<Vec<usize>> {
            let (t, rest) = (vec![0; PIECE_POINTS], vec![1; PIECE_POINTS]);
            let power = |f: &[usize], k: usize| (0..k).fold(vec![0], |acc, _| product_paths(&acc, f));
            (0..=d)
                .map(|i| {
                    product_paths(&power(&t, i), &power(&rest, d - i))
                        .iter()
                        .map(|r| r + 1)
                        .collect()
                })
                .collect()
        };
        let (u, v) = (basis(p), basis(q));
        let row: Vec<usize> = (0..v[0].len())
            .map(|k| v.iter().map(|b| b[k] + 1).max().expect("a row has terms") + q + 1)
            .collect();
        let numerator: Vec<usize> = {
            let terms: Vec<Vec<usize>> = u.iter().map(|ui| product_paths(ui, &row)).collect();
            // In the order of the sum: the first term as it is, every later one added with one rounding.
            (0..terms[0].len())
                .map(|k| terms[1..].iter().fold(terms[0][k], |acc, t| acc.max(t[k]) + 1))
                .collect()
        };
        let curve = vec![0; PIECE_POINTS];
        let n = PIECE_DEGREE * (p + q);
        let (raised, subtracted) = if rational {
            (
                product_paths(&[0; PIECE_POINTS], &numerator),
                product_paths(&numerator, &curve),
            )
        } else {
            (numerator.clone(), product_paths(&vec![0; n - PIECE_DEGREE + 1], &curve))
        };
        let deviation = raised
            .iter()
            .zip(&subtracted)
            .map(|(a, b)| a.max(b) + 1)
            .max()
            .expect("coefficients");
        (deviation, numerator.into_iter().max().expect("coefficients"))
    }

    /// The count of roundings that [`Composed`] carries is at least the count along the program, coefficient by
    /// coefficient, for patches of every degree the exact way takes, polynomial and rational: the bookkeeping misses
    /// no rounding. A count too low by a small factor, which no comparison of values shows, fails here.
    #[test]
    fn the_carried_count_of_roundings_holds_the_count_along_the_program() {
        for rational in [false, true] {
            for p in 1..=MOST_PATCH_DEGREE {
                for q in 1..=MOST_PATCH_DEGREE {
                    let n = PIECE_DEGREE * (p + q);
                    if n + if rational { PIECE_DEGREE } else { 0 } > MOST_COMPOSED_DEGREE {
                        continue;
                    }
                    let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
                    let patch = Patch::new(p, q, region, rational);
                    let plane: [Vec2; PIECE_POINTS] =
                        std::array::from_fn(|i| Vec2::new(0.1 + 0.1 * i as f64, 0.2 + 0.05 * i as f64));
                    let piece = PieceOnSurface {
                        space: [Vec3::ZERO; PIECE_POINTS],
                        plane,
                    };
                    let parts = piece.exact_deviation(&patch).expect("a degree within the capacity");
                    let (deviation, weight) = roundings_along_the_program(p, q, rational);
                    assert!(
                        parts.deviation.roundings >= deviation,
                        "({p}, {q}), {rational}: {} < {deviation}",
                        parts.deviation.roundings
                    );
                    if let Some(w) = parts.weight {
                        assert!(w.roundings >= weight, "({p}, {q}), weight: {} < {weight}", w.roundings);
                    }
                }
            }
        }
    }

    /// The error of a coefficient of the composition in double-double arithmetic: some hundred operations of a relative
    /// error of 2⁻¹⁰⁶ each on coefficients of the size of the cases (up to about 10³ with the patch far out), so below
    /// 2⁻¹⁰⁶ · 2⁷ · 2¹⁰ = 2⁻⁸⁹; the comparisons with it allow that much.
    const DOUBLE_DOUBLE_ROUNDING: f64 = 1.0 / (1u128 << 89) as f64;

    /// The places s at which [`the_inputs_as_taken_move_the_deviation_by_at_most_their_bound`] compares the values:
    /// 257, a step of 1/256 over [0, 1], ends included.
    const MOVED_PLACES: usize = 257;

    /// The value at `s` of the polynomial in Bernstein form with the coefficients `c`, in double-double arithmetic: the
    /// sum of c_k binom(n, k) sᵏ (1 − s)ⁿ⁻ᵏ.
    fn bernstein_at(c: &[Dd], s: f64) -> Dd {
        let n = c.len() - 1;
        let (t, rest) = (Dd::constant(s), Dd::constant(1.0).minus(Dd::constant(s)));
        let power = |x: Dd, k: usize| (0..k).fold(Dd::constant(1.0), |p, _| p.times(x));
        c.iter().enumerate().fold(Dd::constant(0.0), |sum, (k, &ck)| {
            sum.plus(
                ck.times(Dd::constant(binomial(n, k)))
                    .times(power(t, k))
                    .times(power(rest, n - k)),
            )
        })
    }

    /// The rounding of the inputs of the exact way moves the deviation by at most what it claims for it: the exact
    /// composition (in double-double arithmetic) of the inputs as the way takes them (the local parameters at the
    /// middles of their ranges, the points and the curve moved by the first point of the curve, each at the middle of
    /// its range) lies within `moved` of the exact composition of the inputs themselves, as values at
    /// [`MOVED_PLACES`] places, and that of the weights within `weight_moved`: the claim of [`ExactParts`], which
    /// bounds values, not coefficients (the translation leaves W·E as a function unchanged, not its coefficients one
    /// by one). The terms are of the size of the rounding of the data, far below the counted rounding of the
    /// composition, so only this comparison shows that they are carried.
    #[test]
    fn the_inputs_as_taken_move_the_deviation_by_at_most_their_bound() {
        for (s, piece, patch) in rounding_cases() {
            let parts = piece.exact_deviation(&patch).expect("a degree within the capacity");
            let r = patch.region();
            let local = |k: usize, lo: f64, hi: f64| {
                let width = Range::point(hi).minus(Range::point(lo));
                piece
                    .plane
                    .map(|a| Range::middle(Range::point(a.component(k)).minus(Range::point(lo)).over(width)))
            };
            let (tu, tv) = (local(0, r.min.x, r.max.x), local(1, r.min.y, r.max.y));
            let origin = Range::coordinates_of(piece.space[0]);
            let moved = |h: Vec3, w: f64| {
                let h = Range::coordinates_of(h);
                Vec3::new(
                    Range::middle(h[0].minus(Range::point(w).times(origin[0]))),
                    Range::middle(h[1].minus(Range::point(w).times(origin[1]))),
                    Range::middle(h[2].minus(Range::point(w).times(origin[2]))),
                )
            };
            let (p, q) = patch.degrees();
            let mut taken = Patch::new(
                p,
                q,
                Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)),
                patch.is_rational(),
            );
            for i in 0..=p {
                for j in 0..=q {
                    let at = patch.index(i, j);
                    taken.points[at] = moved(patch.points[at], patch.weights[at]);
                    taken.weights[at] = patch.weights[at];
                }
            }
            let taken_piece = PieceOnSurface {
                space: piece.space.map(|c| moved(c, 1.0)),
                plane: std::array::from_fn(|k| Vec2::new(tu[k], tv[k])),
            };
            let (as_taken, weight_as_taken) = deviation_in::<Dd>(&taken_piece, &taken);
            let (itself, weight_itself) = deviation_in::<Dd>(&piece, &patch);
            let gap = |a: Dd, b: Dd| ((a.hi - b.hi) + (a.lo - b.lo)).abs();
            let coordinate = |c: &[[Dd; 3]], k: usize| c.iter().map(|x| x[k]).collect::<Vec<Dd>>();
            let mut largest = 0.0_f64;
            for place in 0..MOVED_PLACES {
                let at = place as f64 / (MOVED_PLACES - 1) as f64;
                let moved_by = pm_numerics::sqrt(
                    (0..3)
                        .map(|k| {
                            gap(
                                bernstein_at(&coordinate(&as_taken, k), at),
                                bernstein_at(&coordinate(&itself, k), at),
                            )
                        })
                        .fold(0.0_f64, |sum, g| sum + g * g),
                );
                largest = largest.max(moved_by);
                assert!(
                    moved_by <= parts.moved.value() + DOUBLE_DOUBLE_ROUNDING,
                    "{s}: the inputs move the deviation at s = {at} by {moved_by}, beyond {:?}",
                    parts.moved
                );
                if !weight_itself.is_empty() {
                    let w = gap(bernstein_at(&weight_as_taken, at), bernstein_at(&weight_itself, at));
                    assert!(
                        w <= parts.weight_moved.value() + DOUBLE_DOUBLE_ROUNDING,
                        "{s}: the inputs move the weight at s = {at} by {w}"
                    );
                }
            }
            assert!(
                largest > DOUBLE_DOUBLE_ROUNDING,
                "{s}: the rounding of the inputs moves nothing here; the case shows nothing"
            );
        }
    }

    /// The places per direction at which [`the_slope_of_a_net_bounds_the_derivative_of_its_patch`] samples a patch.
    const SLOPE_PLACES: usize = 11;

    /// The rounding of a derivative of a patch as evaluated ([`Patch::derivatives_at`]) in units of the largest
    /// coordinate of its points: de Casteljau rounds a few times per level and the differences of points of the size
    /// of the model space lose their leading digits; 16 holds that for the patches of the cases (the plane at 4·10⁵).
    const SLOPE_EVALUATION_ULPS: f64 = 16.0;

    /// The slope of a control net in a local parameter bounds the derivative of its patch in it, and meets it where
    /// the patch is linear in that parameter with equal differences: x = i on a patch of degree 3 in u gives 3 û, whose
    /// derivative 3 is the slope, the differences 1 times the degree. On the polynomial patches of the cases, sampled.
    #[test]
    fn the_slope_of_a_net_bounds_the_derivative_of_its_patch() {
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.5));
        let mut linear = Patch::new(3, 2, region, false);
        for i in 0..=3 {
            for j in 0..=2 {
                let at = linear.index(i, j);
                linear.points[at] = Vec3::new(i as f64, (j * j) as f64, 0.25 * (i * j) as f64);
            }
        }
        let x_of = |at: usize| [linear.points[at].x, 0.0, 0.0];
        assert_eq!(net_slope(&linear, true, x_of).value(), 3.0);
        assert_eq!(net_slope(&linear, false, x_of).value(), 0.0);
        for (s, _, patch) in rounding_cases().into_iter().filter(|(_, _, p)| !p.is_rational()) {
            let r = patch.region();
            let (wu, wv) = (r.max.x - r.min.x, r.max.y - r.min.y);
            let point = |at: usize| [patch.points[at].x, patch.points[at].y, patch.points[at].z];
            let (along_u, along_v) = (
                net_slope(&patch, true, point).value(),
                net_slope(&patch, false, point).value(),
            );
            let (p, q) = patch.degrees();
            let largest = (0..=p)
                .flat_map(|i| (0..=q).map(move |j| (i, j)))
                .fold(0.0_f64, |l, (i, j)| l.max(patch.point(i, j).length()));
            let slack = SLOPE_EVALUATION_ULPS * f64::EPSILON * largest;
            for a in 0..SLOPE_PLACES {
                for b in 0..SLOPE_PLACES {
                    let (x, y) = (
                        a as f64 / (SLOPE_PLACES - 1) as f64,
                        b as f64 / (SLOPE_PLACES - 1) as f64,
                    );
                    let (_, su, sv) = patch.derivatives_at(r.min.x + x * wu, r.min.y + y * wv);
                    assert!((su * wu).length() <= along_u + slack, "{s}: along u at ({x}, {y})");
                    assert!((sv * wv).length() <= along_v + slack, "{s}: along v at ({x}, {y})");
                }
            }
        }
    }

    /// The distance of the surface from its exact piece enters the bound whole: with it the bound of the exact way is
    /// that without it plus the distance, rounded up.
    #[test]
    fn the_distance_of_an_exact_piece_enters_the_bound() {
        let reach = UpperBound::new(1e-3);
        for (s, piece, patch) in rounding_cases() {
            let without = piece.exact_bound(&patch, UpperBound::ZERO).expect("a bound").value();
            let with = piece.exact_bound(&patch, reach).expect("a bound").value();
            assert!(
                with >= without + reach.value() * (1.0 - f64::EPSILON),
                "{s}: {with} against {without}"
            );
        }
    }
}
