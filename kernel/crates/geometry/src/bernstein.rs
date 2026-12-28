//! Pieces of NURBS in Bernstein form, in buffers of fixed size on the stack: a [`Segment`] of a curve over [t0, t1]
//! and a [`Patch`] of a surface over a rectangle. Boxes, normal cones, tangent cones and the check of regularity work
//! on them: a polynomial in Bernstein form lies in the convex hull of its coefficients, and a derivative or a normal
//! is a sum of its coefficients with non-negative weights, so it lies in their convex cone.
//!
//! Rational pieces hold their points homogeneous (w · P) with the weights beside them; all weights are positive, so a
//! rational piece lies in the hull of its projected points P = H / w too.
//!
//! The bounds of the speed of a piece (|C′|, |S_u|, |S_v|) come from the differences of its coefficients as well, for
//! the Lipschitz constants with which the geometric algorithms exclude regions from a search (see [`speed_bound`]).

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;

use pm_numerics::{
    ANGULAR_RESOLUTION, BERNSTEIN_CAPACITY, Box2, Box3, Comparison, InnerProductSpace, JetScalar, LowerBound,
    OrientedBox, Range, UpperBound, Vec2, Vec3, VectorSpace, bernstein_elevate, bernstein_pair_weight,
    bernstein_split_rows_left, bernstein_split_rows_right, bernstein_value_and_slope, binomial, compare_exact,
    compare_with_tolerance, cos, equal_exact, larger_exact, largest_exact, same_parameter, smaller_exact,
    smallest_exact, sqrt, with_places,
};

use crate::analytic_box::box3;
use crate::approximation::HigherDerivativeBounds;
use crate::derivatives::{FOURTH_DERIVATIVES, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER};
use crate::domain::{ParameterAxis, SurfaceSide};
use crate::knots::{KnotVector, MAX_NURBS_DEGREE};
use crate::normal_cone::NormalCone;

/// The places of a [`Segment`]: the largest piece of a curve is the numerator of the derivative of a rational curve,
/// of degree 2p − 1 with 2p coefficients; a knot interval has p + 1, the extension 4. Follows from
/// [`MAX_NURBS_DEGREE`].
pub const SEGMENT_CAPACITY: usize = 2 * MAX_NURBS_DEGREE;

/// A piece of a curve fits the Bernstein forms that the numerics evaluate on the stack.
const _: () = assert!(SEGMENT_CAPACITY <= BERNSTEIN_CAPACITY);

/// The highest degree of a [`Patch`] in one direction. A knot interval of a surface has at most
/// [`MAX_NURBS_DEGREE`]; the transition of the extension of a rational surface of the degree q has 3q along its side,
/// the degree of the side data over the common denominator w³, and is itself rational. So 3 · [`MAX_NURBS_DEGREE`].
pub const MAX_PATCH_DEGREE: usize = 3 * MAX_NURBS_DEGREE;

/// The places of a [`Patch`] in one direction, a row or a column of its coefficients, and of a factor of a product of
/// patches ([`Grid::product`]): one more than [`MAX_PATCH_DEGREE`].
pub const PATCH_POINTS: usize = MAX_PATCH_DEGREE + 1;

/// A row of a patch fits the Bernstein forms that the numerics evaluate on the stack.
const _: () = assert!(PATCH_POINTS <= BERNSTEIN_CAPACITY);

/// The most coefficients a numerator of the normal ([`NormalBuffer`]) has in one direction: the numerator of a rational
/// patch of the degree p has the degree 3p − 1 (a polynomial one 2p − 1), so 3 · [`MAX_PATCH_DEGREE`].
pub const NORMAL_POINTS: usize = 3 * MAX_PATCH_DEGREE;

/// The places of a [`Patch`]: a knot interval has (p + 1)(q + 1) control points, the transition of the extension of a
/// rational surface (3 + 1)(3q + 1). The larger of both for p = q = [`MAX_NURBS_DEGREE`].
pub const PATCH_CAPACITY: usize = {
    let interval = (MAX_NURBS_DEGREE + 1) * (MAX_NURBS_DEGREE + 1);
    let transition = 4 * PATCH_POINTS;
    if interval > transition { interval } else { transition }
};

/// A bound of the rounding of the cosine of the angle between a unit axis and a coefficient, (axis · c) / |c|, in units
/// of the spacing ε = 2u of `f64` at 1, for the choice of the coefficients whose angle [`coefficient_cone_within`]
/// computes: the scalar product of three products and two sums errs by at most γ₃ |axis| |c| ≈ 3u |c|, the length
/// √(c · c) by about 2u relative, the division by u, and the axis, normalized from a rounded sum, has |axis| within
/// 3u of 1: below 10u for one cosine and 20u for the difference of two, against the 32u of this bound. It chooses
/// candidates only (a coefficient with a larger true angle has a computed cosine below the least plus this), and the
/// angle of each candidate bounds the cone; so it is a threshold, not a widening, and outward rounding of the angles
/// does not replace it.
pub const COSINE_ROUNDING: f64 = 16.0;

/// The cone of directions around coefficients that are exact: [`coefficient_cone_within`] without noise.
#[cfg(test)]
pub fn coefficient_cone<P: InnerProductSpace>(coefficients: impl Iterator<Item = P> + Clone) -> Option<(P, f64)> {
    coefficient_cone_within(coefficients, 0.0)
}

/// The cone of directions around coefficients that are known only within `noise`, their rounding: the axis is the
/// normalized sum of the normalized coefficients in their order, the half angle the largest angle between the axis and
/// a coefficient, grown by the angular resolution; coefficients of length 0 fall away. Empty if all are 0 or the half
/// angle reaches π/2 within the angular resolution: then the sum of the coefficients with non-negative weights may
/// vanish, and nothing can be said. A sum of the coefficients with non-negative weights summing to 1 moves by at most
/// `noise`, and its length is at least cos(half) times the shortest coefficient, so its direction turns by at most
/// noise / (cos(half) · shortest) to first order, which grows the half angle. Empty as well if the half angle so grown
/// reaches π/2.
///
/// The half angle is the largest angle among the coefficients whose cosine to the axis lies within
/// [`COSINE_ROUNDING`] of the least cosine. The noise is a bound of its own beside the angular resolution: a sum of
/// products of nearly parallel factors loses digits without limit as they turn parallel.
///
/// # Parameters
/// - `coefficients`: the coefficients; a sum of them with non-negative weights is what the cone is to hold.
/// - `noise`: a bound of the rounding of a coefficient, in the unit of the coefficients.
///
/// # Returns
/// The axis and the half angle; empty where nothing can be said.
///
/// # Preconditions
/// `noise` ≥ 0.
///
/// # Cost
/// A square root, two scalar products and two divisions per coefficient, an angle per coefficient near the largest
/// angle, a cosine; a number per coefficient, on the stack up to [`CONE_PLACES`] of them.
pub fn coefficient_cone_within<P: InnerProductSpace>(
    coefficients: impl Iterator<Item = P> + Clone,
    noise: f64,
) -> Option<(P, f64)> {
    assert!(
        compare_exact(noise, 0.0, "a bound as given, checked as the precondition") != Ordering::Less,
        "a bound of a rounding is not negative, got {noise}"
    );
    let count = coefficients.clone().count();
    if count <= CONE_PLACES {
        with_places::<CONE_PLACES, _, _>(count, 0.0, |places| cone_in(coefficients, noise, places))
    } else {
        cone_in(coefficients, noise, &mut vec![0.0; count])
    }
}

/// The most coefficients whose lengths [`coefficient_cone_within`] keeps on the stack: more than the normal of a
/// rational biquintic patch has (225). A curve may have any number of control points.
const CONE_PLACES: usize = 1024;

/// [`coefficient_cone_within`] with a place per coefficient, for its length and then for its cosine to the axis.
/// Compiled once per kind of coefficients, not once per length of the places.
#[inline(never)]
fn cone_in<P: InnerProductSpace>(
    coefficients: impl Iterator<Item = P> + Clone,
    noise: f64,
    places: &mut [f64],
) -> Option<(P, f64)> {
    let mut sum = P::ZERO;
    let mut shortest = f64::INFINITY;
    let mut any = false;
    for (c, place) in coefficients.clone().zip(&mut *places) {
        let l = sqrt(c.dot(c));
        *place = l;
        if compare_exact(
            l,
            0.0,
            "a length as computed: only a coefficient of length 0 has no direction, any other one normalizes",
        ) == Ordering::Greater
        {
            sum = sum + c * (1.0 / l);
            any = true;
            shortest = smaller_exact(
                shortest,
                l,
                "lengths of one set of coefficients, the shortest of which bounds them; a tie changes nothing",
            );
        }
    }
    let length = sqrt(sum.dot(sum));
    if !any
        || compare_exact(
            length,
            0.0,
            "a length as computed: only a sum of length 0 has no axis, the cone of a short one is checked below",
        ) == Ordering::Equal
    {
        return None;
    }
    let axis = sum * (1.0 / length);
    // The largest angle from the axis: the smallest cosine, and the angle of every coefficient whose cosine lies
    // within the rounding of that one, of which the largest bounds the cone.
    for (c, place) in coefficients.clone().zip(&mut *places) {
        // Only a coefficient of length 0 has no direction; it adds no angle, as a cosine beyond every other.
        *place = if equal_exact(place, &0.0, "a length as computed: only 0 has no direction") {
            f64::INFINITY
        } else {
            axis.dot(c) / *place
        };
    }
    let least = smallest_exact(
        places.iter().copied(),
        1.0,
        "cosines of angles to one axis, the least of which belongs to the largest angle; a tie changes nothing",
    );
    let reach = least + COSINE_ROUNDING * f64::EPSILON;
    let half = largest_exact(
        coefficients
            .zip(&*places)
            .filter(|&(_, &cosine)| {
                compare_exact(
                    cosine,
                    reach,
                    "a cosine against the least with its rounding: only one beyond holds a smaller angle",
                ) != Ordering::Greater
            })
            .map(|(c, _)| axis.angle(c)),
        0.0,
        "angles to one axis, the largest of which bounds the cone; a tie changes nothing",
    ) + ANGULAR_RESOLUTION;
    // Within the angular resolution of π/2 the sum may vanish as well as not: the measurement does not decide, and
    // nothing can be said.
    let opens = |half: f64| match compare_with_tolerance(half, FRAC_PI_2, ANGULAR_RESOLUTION) {
        Comparison::Less => false,
        Comparison::Within | Comparison::Greater => true,
    };
    if opens(half) {
        return None;
    }
    let half = half + noise / (cos(half) * shortest);
    (!opens(half)).then_some((axis, half))
}

/// [`coefficient_cone_within`] as a cone of directions in space: no statement where it is empty.
pub fn cone_of(coefficients: impl Iterator<Item = Vec3> + Clone) -> NormalCone {
    cone_within(coefficients, 0.0)
}

/// The cone about a box of normals: the cone of its corners ([`cone_of`]), which holds every vector of a box that
/// misses the origin, each a sum of the corners with non-negative weights; the whole sphere where the box holds the
/// origin or is unbounded.
pub(crate) fn cone_of_box(normals: Box3) -> NormalCone {
    if !normals.is_finite() || normals.contains(Vec3::ZERO) {
        return NormalCone::all();
    }
    cone_of(normals.corners().into_iter())
}

/// The cone about the box of the cross products of vectors in the coordinate ranges `su` and `sv`
/// ([`pm_numerics::cross_of_ranges`], [`cone_of_box`]).
pub(crate) fn cone_of_ranges(su: [Range; 3], sv: [Range; 3]) -> NormalCone {
    cone_of_box(box3(pm_numerics::cross_of_ranges(su, sv)))
}

/// [`coefficient_cone_within`] as a cone of directions in space: no statement where it is empty.
fn cone_within(coefficients: impl Iterator<Item = Vec3> + Clone, noise: f64) -> NormalCone {
    match coefficient_cone_within(coefficients, noise) {
        Some((axis, half)) => NormalCone::new(axis, half),
        None => NormalCone::all(),
    }
}

/// The cone of the directions of a product f × g of two polynomials with vector coefficients in two parameters, in
/// Bernstein form, without forming it in a higher degree: the coefficients of the product have the degrees f + g, and a
/// value of the product is a sum of them with non-negative weights ([`coefficient_cone_within`]).
///
/// # Parameters
/// - `f`, `g`: the first and the second factor.
/// - `noise`: a bound of the rounding of a coefficient of the product, in the unit of the product.
///
/// # Returns
/// The cone; no statement where the coefficients do not lie within π/2 of their axis.
///
/// # Preconditions
/// `noise` ≥ 0.
///
/// # Cost
/// That of the product, a cross product per pair of coefficients, and the cone over its coefficients. One allocation of
/// the grid of the product.
pub fn cross_product_cone(f: VectorNet<'_>, g: VectorNet<'_>, noise: f64) -> NormalCone {
    cone_within(Grid::cross(f, g).coefficients(), noise)
}

/// A bound of the speed of a rational Bernstein piece of `degree` over [t0, t1] (a polynomial one has all weights 1),
/// from its coefficients about a centre c, in any seminorm |·|: with `centred` the largest |Δ(H − w · c)ₖ| (the
/// differences of neighbouring homogeneous coefficients along the direction, centred), `weight_change` the largest
/// |Δwₖ|, `radius` the largest |Pₖ − c| over the projected points and `lightest` the smallest weight,
///
/// |C′| ≤ degree / (t1 − t0) · (centred + radius · weight_change) / lightest.
///
/// Proof: H − w · c = w · (C − c), so (H − w · c)′ = w′ · (C − c) + w · C′ and C′ = ((H − w · c)′ − w′ · (C − c)) / w.
/// The derivative of a Bernstein form of degree n over [t0, t1] is n / (t1 − t0) times the Bernstein form of degree
/// n − 1 of the differences of its coefficients, a convex combination of them, so |(H − w · c)′| ≤ degree / (t1 − t0)
/// · centred and |w′| ≤ degree / (t1 − t0) · weight_change; C is a convex combination of the projected points (the
/// weights are positive), so |C − c| ≤ radius; and w is a convex combination of the weights, so w ≥ lightest. A
/// seminorm is convex, which is all the convex combinations ask. For a polynomial piece the weights do not change,
/// and the bound is degree / (t1 − t0) · max |ΔPₖ|, the hull of the hodograph.
///
/// The callers take the centroid of the projected points as c, so that the bound does not depend on where the piece
/// lies.
/// A piece without width (t1 within the parameter resolution of t0) carries no derivative in its coefficients: ∞.
/// A piece of degree 0 is constant: 0.
fn speed_bound(degree: usize, t0: f64, t1: f64, centred: f64, weight_change: f64, radius: f64, lightest: f64) -> f64 {
    if degree == 0 {
        return 0.0;
    }
    if same_parameter(t0, t1) {
        return f64::INFINITY;
    }
    degree as f64 / (t1 - t0) * (centred + radius * weight_change) / lightest
}

/// Replaces the Bernstein coefficients `points` and `weights` of a piece over `range` = [t0, t1] by those of the same
/// piece over `part` = [a, b] ⊆ [t0, t1], with de Casteljau on both alike: split at a, keep the right part, split it at
/// b, keep the left part. An end of the part that is an end of the piece needs no split; one a rounding inside it
/// splits off a sliver exactly, de Casteljau at a local parameter near 0 or 1. For the pieces of curves
/// ([`Segment::subdivided`]) and the rows and columns of patches ([`Patch::subdivided`]) alike.
///
/// `weights` is empty for a piece that is not rational: its weights are 1 and stay 1. The coefficients of `across`
/// pieces over the same range are cut at once where they stand in rows, coefficient i of piece j at i · `across` + j: the
/// columns of a patch.
///
/// # Preconditions
/// `across` ≥ 1; `points` has at least one row and whole rows; `weights` has as many entries or none; t0 < t1.
///
/// # Cost
/// Two steps of de Casteljau on each, O(degree² · `across`), no allocation.
fn cut_coefficients<P: VectorSpace>(
    points: &mut [P],
    weights: &mut [f64],
    across: usize,
    (t0, t1): (f64, f64),
    (a, b): (f64, f64),
) {
    // The sizes of a bicubic and a biquintic patch and of their normals, along either direction: the same function with
    // them as constants, for which the compiler unrolls the loops.
    match (points.len() / across, across) {
        (4, 1) => cut_rows(4, 1, points, weights, (t0, t1), (a, b)),
        (4, 4) => cut_rows(4, 4, points, weights, (t0, t1), (a, b)),
        (6, 1) => cut_rows(6, 1, points, weights, (t0, t1), (a, b)),
        (6, 6) => cut_rows(6, 6, points, weights, (t0, t1), (a, b)),
        (9, 1) => cut_rows(9, 1, points, weights, (t0, t1), (a, b)),
        (9, 9) => cut_rows(9, 9, points, weights, (t0, t1), (a, b)),
        (10, 1) => cut_rows(10, 1, points, weights, (t0, t1), (a, b)),
        (10, 10) => cut_rows(10, 10, points, weights, (t0, t1), (a, b)),
        (rows, across) => cut_rows(rows, across, points, weights, (t0, t1), (a, b)),
    }
}

/// [`cut_coefficients`] of `rows` rows of `across` coefficients. Inlined at every call, for the calls whose sizes are
/// constants.
#[inline(always)]
fn cut_rows<P: VectorSpace>(
    rows: usize,
    across: usize,
    points: &mut [P],
    weights: &mut [f64],
    (t0, t1): (f64, f64),
    (a, b): (f64, f64),
) {
    let points = &mut points[..rows * across];
    if compare_exact(
        a,
        t0,
        "a subrange given within the piece: an equal end is the end of the piece",
    ) == Ordering::Greater
    {
        let x = (a - t0) / (t1 - t0);
        bernstein_split_rows_right(points, across, x);
        if !weights.is_empty() {
            bernstein_split_rows_right(weights, across, x);
        }
    }
    if compare_exact(
        b,
        t1,
        "a subrange given within the piece: an equal end is the end of the piece",
    ) == Ordering::Less
    {
        let x = (b - a) / (t1 - a);
        bernstein_split_rows_left(points, across, x);
        if !weights.is_empty() {
            bernstein_split_rows_left(weights, across, x);
        }
    }
}

/// The weights of the four control points of a segment of a uniform cubic B-spline in its four Bézier points: row j
/// holds the weights of the control points p₀ … p₃ in the Bézier point bⱼ of the interval between the knots of p₁ and
/// p₂. The values 1/6, 2/3 and 1/6 of the three cubic B-splines that do not vanish at a knot of a uniform knot vector
/// stand at the ends (b₀ = (p₀ + 4 p₁ + p₂) / 6, b₃ = (p₁ + 4 p₂ + p₃) / 6), and the thirds at one third of the
/// interval (b₁ = (2 p₁ + p₂) / 3, b₂ = (p₁ + 2 p₂) / 3). Every row sums to 1: the segment is affine in its points.
pub const UNIFORM_CUBIC_BEZIER_WEIGHTS: [[f64; 4]; 4] = [
    [1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0, 0.0],
    [0.0, 2.0 / 3.0, 1.0 / 3.0, 0.0],
    [0.0, 1.0 / 3.0, 2.0 / 3.0, 0.0],
    [0.0, 1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0],
];

/// A piece of a curve in Bernstein form over [t0, t1]; P is `Vec3` or `Vec2`.
///
/// Invariant: `degree` + 1 places are used, `degree` < [`SEGMENT_CAPACITY`]; all weights are positive (1 for a piece
/// that is not rational); rational points are homogeneous (w · P). Established by its creators in this module.
///
/// # Cost
/// 22 points and weights on the stack: about 0.7 KB for `Vec3`.
#[derive(Clone, Copy, Debug)]
pub struct Segment<P> {
    pub(crate) degree: usize,
    pub(crate) t0: f64,
    pub(crate) t1: f64,
    pub(crate) points: [P; SEGMENT_CAPACITY],
    pub(crate) weights: [f64; SEGMENT_CAPACITY],
    pub(crate) rational: bool,
}

/// A point of a Bernstein form whose D coordinates interval arithmetic encloses one by one: a number (D = 1), a point
/// of the plane (2) or of space (3), a point of the cross section of a blend (9).
pub trait Coordinates<const D: usize>: VectorSpace {
    /// The coordinates, in a fixed order.
    fn coordinates(self) -> [f64; D];
}

impl Coordinates<1> for f64 {
    fn coordinates(self) -> [f64; 1] {
        [self]
    }
}

impl Coordinates<2> for Vec2 {
    fn coordinates(self) -> [f64; 2] {
        [self.x, self.y]
    }
}

impl Coordinates<3> for Vec3 {
    fn coordinates(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }
}

/// The largest magnitude of the `numbers` in their ranges: the norm of a function for
/// [`Segment::derivative_bounds_over`].
pub(crate) fn magnitude_of(numbers: &[[Range; 1]]) -> UpperBound {
    numbers.iter().fold(UpperBound::ZERO, |largest, [number]| {
        largest.larger(UpperBound::new(number.largest_magnitude()))
    })
}

/// The largest length of the `vectors` of space from the ranges of their coordinates ([`UpperBound::longest_over`]):
/// the norm of a curve in space for [`Segment::derivative_bounds_over`].
pub(crate) fn length_of(vectors: &[[Range; 3]]) -> UpperBound {
    UpperBound::longest_over(vectors.iter().copied())
}

/// The coordinates of a point as ranges of one number each.
fn ranges_of<const D: usize>(p: impl Coordinates<D>) -> [Range; D] {
    p.coordinates().map(Range::point)
}

/// Calls `visit(k, coefficients)` for k = 0 … K − 1 with the ranges of the coordinates of the Bernstein coefficients
/// of the k-th derivative of the polynomial with the Bernstein coefficients `points` over [t0, t1], cut to a part that
/// holds [a, b]: they hold the k-th derivative over [a, b] (convex combinations of them), also after the rounding.
/// The k-th hodograph of the whole piece first, (n − k + 1) / (t1 − t0) times the differences of the (k − 1)-th, then
/// its cut by de Casteljau, c ← c + (c′ − c) x, at x rounded outward from the ends of the part (so that the part cut
/// holds [a, b]); every operation on ranges, rounded outward.
///
/// # Preconditions
/// t0 < t1, both finite; t0 ≤ a ≤ b ≤ t1; 1 ≤ `points.len()` ≤ [`SEGMENT_CAPACITY`]; no coordinate is NaN.
///
/// # Cost
/// O(K · D · n²) operations on ranges for n points, no allocation.
pub(crate) fn derivative_coefficient_ranges<const D: usize, const K: usize>(
    points: &[[Range; D]],
    range: (f64, f64),
    part: (f64, f64),
    visit: impl FnMut(usize, &[[Range; D]]),
) {
    // The degree of nearly every piece is at most 5; its buffers are filled for each call, so they are not laid out for
    // the highest one.
    const QUINTIC_POINTS: usize = 6;
    match points.len() {
        1..=QUINTIC_POINTS => derivative_coefficient_ranges_within::<D, K, QUINTIC_POINTS>(points, range, part, visit),
        _ => derivative_coefficient_ranges_within::<D, K, SEGMENT_CAPACITY>(points, range, part, visit),
    }
}

/// [`derivative_coefficient_ranges`] with buffers of `CAPACITY` places, at least as many as there are points.
fn derivative_coefficient_ranges_within<const D: usize, const K: usize, const CAPACITY: usize>(
    points: &[[Range; D]],
    (t0, t1): (f64, f64),
    (a, b): (f64, f64),
    mut visit: impl FnMut(usize, &[[Range; D]]),
) {
    let mut n = points.len();
    assert!(
        (1..=CAPACITY).contains(&n),
        "a piece has 1 to {CAPACITY} coefficients, got {n}"
    );
    let mut coefficients = [[Range::point(0.0); D]; CAPACITY];
    coefficients[..n].copy_from_slice(points);
    let width = Range::point(t1).minus(Range::point(t0));
    // The fractions of the ends of the part across the piece, the start rounded down and the end up.
    let start = Range::point(a).minus(Range::point(t0)).over(width).lo();
    let end = Range::point(b).minus(Range::point(t0)).over(width).hi();
    let (start, end) = (
        larger_exact(
            start,
            0.0,
            "a fraction rounded down, 0 where it falls below; a tie changes nothing",
        ),
        smaller_exact(
            end,
            1.0,
            "a fraction rounded up, 1 where it rises beyond; a tie changes nothing",
        ),
    );
    let whole = compare_exact(start, 0.0, "a fraction cut to 0") == Ordering::Equal
        && compare_exact(end, 1.0, "a fraction cut to 1") == Ordering::Equal;
    // The end of the part within the piece cut at its start: (end − start) / (1 − start), rounded up.
    let rest = Range::point(end)
        .minus(Range::point(start))
        .over(Range::point(1.0).minus(Range::point(start)))
        .hi();
    let rest = smaller_exact(
        rest,
        1.0,
        "a fraction rounded up, 1 where it rises beyond; a tie changes nothing",
    );
    for k in 0..K {
        if k > 0 {
            if n == 1 {
                coefficients[0] = [Range::point(0.0); D];
            } else {
                let scale = Range::point((n - 1) as f64).over(width);
                for i in 0..n - 1 {
                    let (p, q) = (coefficients[i], coefficients[i + 1]);
                    coefficients[i] = std::array::from_fn(|d| q[d].minus(p[d]).times(scale));
                }
                n -= 1;
            }
        }
        // A constant is the same over every part.
        if whole || n == 1 {
            visit(k, &coefficients[..n]);
            continue;
        }
        // On midpoints with one radius per coordinate ([`CUT_ROUNDINGS`]): the part from the start on, the last
        // coefficient of each level of de Casteljau at the start; of that, the part up to the end, the first
        // coefficient of each level at the rest.
        let mut middles = [[0.0; D]; CAPACITY];
        let (radius, size) = Range::middles_of(&coefficients[..n], &mut middles[..n]);
        let step = |a: [f64; D], b: [f64; D], x: f64| -> [f64; D] { std::array::from_fn(|d| a[d] + (b[d] - a[d]) * x) };
        // A part from the start of the piece on leaves every coefficient as it is: a + (b − a) · 0 is a, exactly.
        let from_start =
            compare_exact(start, 0.0, "a fraction of the piece as computed: only 0 cuts nothing") == Ordering::Equal;
        for r in 1..if from_start { 1 } else { n } {
            for i in 0..n - r {
                middles[i] = step(middles[i], middles[i + 1], start);
            }
        }
        for r in 1..n {
            for i in (r..n).rev() {
                middles[i] = step(middles[i - 1], middles[i], rest);
            }
        }
        // Every step adds at most 5u (|a| + |b|) ≤ 10u · the largest magnitude, which the steps keep within a hair of
        // the largest of the start (convex combinations); a coefficient passes 2 (n − 1) steps.
        let steps = UpperBound::new((2 * (n - 1)) as f64 * CUT_ROUNDINGS * f64::EPSILON / 2.0);
        let mut cut = coefficients;
        for d in 0..D {
            // Coefficients 0 stay 0 through every step, exactly.
            if compare_exact(
                size[d] + radius[d].value(),
                0.0,
                "magnitudes as they stand: only 0 is no number to round",
            ) == Ordering::Equal
            {
                continue;
            }
            let largest = (UpperBound::new(size[d]) + radius[d]) * UpperBound::new(CUT_GROWTH);
            let grown = radius[d] + steps * largest + UpperBound::new(CUT_UNDERFLOW);
            for (slot, m) in cut.iter_mut().zip(&middles).take(n) {
                slot[d] = Range::around(m[d], grown.value());
            }
        }
        visit(k, &cut[..n]);
    }
}

/// The roundings of one step a + (b − a) x of de Casteljau, x ∈ [0, 1], in units of u (|a| + |b|) for u = 2⁻⁵³: the
/// difference errs by u |b − a|, the product by u |(b − a) x|, the sum by u |a + (b − a) x|, each at most u (|a| + |b|)
/// to the first order; five with the second order and the rounding of x. So a cut of n coefficients in two runs of de
/// Casteljau, each coefficient through 2 (n − 1) steps, errs by at most 2 (n − 1) · 2 · 5u times the largest magnitude
/// of a coefficient on the way ([`derivative_coefficient_ranges`]).
const CUT_ROUNDINGS: f64 = 10.0;

/// The growth of the largest magnitude of a coefficient on the way through the steps of a cut over that at its start:
/// the steps form convex combinations, which stay within the start, and their roundings add at most 2 (n − 1) · 10u ≤
/// 2⁻⁴⁶ of it for the largest piece; 1 + 2⁻¹⁰ holds it with room. Follows from [`CUT_ROUNDINGS`] and
/// [`SEGMENT_CAPACITY`].
const CUT_GROWTH: f64 = 1.0 + 1.0 / 1024.0;

/// An absolute bound of what the subnormal numbers add to the rounding of a cut: a step below 2⁻¹⁰²² errs by up to
/// three halves of the least subnormal number, 2⁻¹⁰⁷⁴; a thousand steps (2¹⁰) stay below 2⁻¹⁰⁶⁴ = 2⁻¹⁰²² · 2⁻⁵² · 2¹⁰.
/// Follows from the format.
const CUT_UNDERFLOW: f64 = f64::MIN_POSITIVE * f64::EPSILON * 1024.0;

/// Hermite coefficients over a span of width h. The input lists
/// contain successive derivatives at its two ends. Supply the affine
/// accumulation for the point arithmetic of the caller.
pub(crate) fn hermite_controls<P: Copy, S: JetScalar>(
    h: S,
    start: &[P],
    end: &[P],
    out: &mut [P],
    zero: P,
    add_scaled: impl Fn(P, P, S) -> P,
) {
    assert!(!start.is_empty() && start.len() == end.len() && out.len() == 2 * start.len());
    let n = out.len() - 1;
    for j in 0..start.len() {
        let (mut forward, mut backward) = (zero, zero);
        let (mut choose, mut scale, mut sign) = (1.0, S::constant(1.0), 1.0);
        for k in 0..=j {
            let weight = scale.scaled(choose);
            forward = add_scaled(forward, start[k], weight);
            backward = add_scaled(backward, end[k], weight.scaled(sign));
            choose *= (j - k) as f64 / (k + 1) as f64;
            scale = scale.times(h.over(S::constant((n - k) as f64)));
            sign = -sign;
        }
        out[j] = forward;
        out[n - j] = backward;
    }
}

/// The controls over [a, b], obtained by mapping the two arguments
/// into the unit domain of the Bernstein coefficients.
fn continued_controls<T: Copy, S: JetScalar>(
    (start, end): (S, S),
    controls: &[T],
    (a, b): (f64, f64),
    out: &mut [T],
    blend: impl Fn(T, T, S) -> T,
) {
    let width = end.minus(start);
    let at = |x| S::constant(x).minus(start).over(width);
    // Consume every copy of a before b, preserving the order of the
    // arguments in the scalar blossom and in its interval enclosure.
    blossom_row::<SEGMENT_CAPACITY, _, _>(controls, (at(a), at(b)), out, blend, |n| n);
}

/// Whether a part of a piece is the whole of it, whose coefficients are then those of the part as they stand.
fn is_whole(piece: (f64, f64), part: (f64, f64)) -> bool {
    equal_exact(
        &part,
        &piece,
        "the ends of a part and of its piece, the same numbers where it is whole",
    )
}

/// [`continued_controls`] of controls on ranges over [t0, t1] to [a, b], on their middles with a radius per control
/// ([`blossoms_around`]). The coefficients hold those of the polynomial over exactly [a, b] that every choice of the
/// controls in their ranges gives, as the blossom in interval arithmetic does, at a fraction of its operations; over
/// the whole piece they are the controls themselves.
///
/// # Preconditions
/// t0 < t1 and a ≤ b, all finite; the ranges are finite; `controls` has at most [`SEGMENT_CAPACITY`] entries and
/// `out` as many.
///
/// # Cost
/// O(n²) steps on numbers and on bounds, no allocation.
fn continued_controls_around(
    (t0, t1): (f64, f64),
    controls: &[[Range; 3]],
    (a, b): (f64, f64),
    out: &mut [[Range; 3]],
) {
    let n = controls.len();
    if is_whole((t0, t1), (a, b)) {
        out.copy_from_slice(controls);
        return;
    }
    let width = Range::point(t1).minus(Range::point(t0));
    let at = |x: f64| {
        let fraction = Range::point(x).minus(Range::point(t0)).over(width);
        let middle = fraction.middle();
        (middle, fraction.reach_from(middle))
    };
    let mut around = [([0.0; 3], UpperBound::ZERO); SEGMENT_CAPACITY];
    for (slot, c) in around.iter_mut().zip(controls) {
        let middles = c.map(|r| r.middle());
        let radius = (0..3).fold(UpperBound::ZERO, |r, d| r.larger(c[d].reach_from(middles[d])));
        *slot = (middles, radius);
    }
    let mut blossomed = around;
    blossoms_around(&around[..n], [at(a), at(b)], &mut blossomed[..n]);
    for (slot, (middles, radius)) in out.iter_mut().zip(&blossomed[..n]) {
        *slot = middles.map(|m| Range::around(m, radius.value()));
    }
}

/// A coefficient of a polynomial on its middle with a radius: every coordinate of the coefficient lies within the
/// radius of that of the middle.
pub(crate) type Around = ([f64; 3], UpperBound);

/// The blossoms of the coefficients `controls` of a polynomial over [0, 1] at the two arguments `ends`, each a middle
/// with a radius, into `out`: the coefficients over the part between them, which may reach beyond [0, 1]. Steps
/// c ← c + (c′ − c) x at the middle of each argument, and per step a bound of what the radii and the roundings add,
/// carried along. With p = pₘ ± r_p, q = qₘ ± r_q and an argument x = xₘ ± r_x, p (1 − x) + q x lies within
/// (|1 − xₘ| + r_x) r_p + (|xₘ| + r_x) r_q + r_x |qₘ − pₘ| of pₘ + (qₘ − pₘ) xₘ, which the step computes within
/// [`STEP_ROUNDINGS`] · u · max(1, |xₘ|) (|pₘ| + |qₘ|) and [`STEP_UNDERFLOW`] (the largest over the coordinates); every
/// bound rounded up. A width of an argument thus counts by the difference of the coefficients it blends, the speed of
/// the polynomial, and not by their size.
///
/// # Preconditions
/// Middles, radii and arguments are finite; `controls` is not empty and has at most [`SEGMENT_CAPACITY`] entries, `out`
/// as many.
///
/// # Cost
/// O(n²) steps on numbers and on bounds, no allocation.
pub(crate) fn blossoms_around(controls: &[Around], ends: [(f64, UpperBound); 2], out: &mut [Around]) {
    let [a, b] = ends.map(StepArgument::new);
    blossom_row::<SEGMENT_CAPACITY, _, _>(controls, (a, b), out, step_around, |n| n);
}

/// The Bernstein basis of degree N − 1 over [0, 1] at one argument, for many polynomials with exact coefficients at
/// that argument, as the columns of all patches of one row at one parameter: each polynomial then takes N products and
/// one bound, where de Casteljau ([`blossoms_around`]) takes N (N − 1) / 2 steps on numbers and bounds.
///
/// The value is taken about the first coefficient, c₀ + Σ Bᵢ (cᵢ − c₀), the same polynomial since the weights sum to
/// one: the width of the argument and the roundings then count by the differences of the coefficients, the spread of
/// the polynomial, and not by their size. Each weight Bᵢ is enclosed over the argument in interval arithmetic, with
/// middle mᵢ and radius rᵢ. With dᵢ = cᵢ ⊖ c₀ and Dᵢ = (1 + 2u) |dᵢ| ≥ |cᵢ − c₀|, the sum s of mᵢ dᵢ, in order, lies
/// within γ_{N+1} Σ |mᵢ| Dᵢ of Σ mᵢ (cᵢ − c₀) (N products of a rounded difference, γ_k = k u / (1 − k u),
/// u = 2⁻⁵³), that within Σ rᵢ Dᵢ of Σ Bᵢ (cᵢ − c₀) anywhere in the argument, and the value v = c₀ ⊕ s within 2u |v| of
/// c₀ + s.
///
/// Invariant: `middles[i]` is the middle of an enclosure of Bᵢ over the argument and `weights[i]` bounds the radius of
/// that enclosure plus γ_{N+1} |mᵢ|, rounded up. Established by [`BasisAround::at`].
pub(crate) struct BasisAround<const N: usize> {
    middles: [f64; N],
    weights: [UpperBound; N],
}

impl<const N: usize> BasisAround<N> {
    /// The basis at the argument `at`, a middle with a radius, which may lie beyond [0, 1].
    ///
    /// # Preconditions
    /// 1 ≤ N ≤ [`SEGMENT_CAPACITY`]; the middle and the radius of `at` are finite.
    ///
    /// # Cost
    /// O(N²) products of ranges, once for all the polynomials evaluated at the argument.
    pub(crate) fn at((middle, radius): (f64, UpperBound)) -> Self {
        assert!(
            (1..=SEGMENT_CAPACITY).contains(&N) && middle.is_finite() && radius.is_finite(),
            "a basis of a degree a segment holds at a finite argument"
        );
        let x = Range::around(middle, radius.value());
        let y = Range::point(1.0).minus(x);
        let degree = N - 1;
        // γ_{N+1}, rounded up: (N + 1) u over a lower bound of 1 − (N + 1) u.
        let roundings = UpperBound::new((N + 1) as f64 * UNIT_ROUNDOFF);
        let gamma = roundings.over(LowerBound::new(1.0).minus(roundings));
        let mut middles = [0.0; N];
        let mut weights = [UpperBound::ZERO; N];
        for (i, (m, w)) in middles.iter_mut().zip(&mut weights).enumerate() {
            let power = |base: Range, n: usize| (0..n).fold(Range::point(1.0), |p, _| p.times(base));
            let weight = power(x, i).times(power(y, degree - i)).scaled(binomial(degree, i));
            *m = weight.middle();
            *w = weight.reach_from(*m) + gamma * UpperBound::new(m.abs());
        }
        Self { middles, weights }
    }

    /// The value at the argument of the polynomial over [0, 1] with the exact coefficients `controls`: a point with the
    /// bound of its distance in every coordinate ([`BasisAround`]), with [`STEP_UNDERFLOW`] per product for what the
    /// subnormal numbers add.
    ///
    /// # Preconditions
    /// The coefficients are finite.
    ///
    /// # Cost
    /// 3 N differences, products and sums on numbers and N products on bounds, no allocation.
    pub(crate) fn value(&self, controls: &[[f64; 3]; N]) -> Around {
        let first = controls[0];
        let mut sum = [0.0; 3];
        let mut radius = UpperBound::new(N as f64 * STEP_UNDERFLOW);
        for ((c, m), w) in controls.iter().zip(&self.middles).zip(&self.weights) {
            let mut spread = UpperBound::ZERO;
            for ((s, x), x0) in sum.iter_mut().zip(c).zip(&first) {
                let difference = x - x0;
                *s += m * difference;
                spread = spread.larger(UpperBound::new(difference.abs()));
            }
            radius = radius + *w * spread.scaled(1.0 + 2.0 * UNIT_ROUNDOFF);
        }
        let value = std::array::from_fn(|d| first[d] + sum[d]);
        let size = value
            .iter()
            .fold(UpperBound::ZERO, |s, x| s.larger(UpperBound::new(x.abs())));
        (value, radius + size.scaled(2.0 * UNIT_ROUNDOFF))
    }
}

/// The unit roundoff u = 2⁻⁵³ of a rounding to the nearest: half the distance from 1 to the next number. Follows from
/// the format.
const UNIT_ROUNDOFF: f64 = f64::EPSILON / 2.0;

/// An argument of the steps of [`blossoms_around`], a middle xₘ with a radius r_x, with the bounds every step at it
/// takes: the weights |1 − xₘ| + r_x and |xₘ| + r_x of the radii of the two coefficients it blends, and its rounding per
/// magnitude of the coefficients, [`STEP_ROUNDINGS`] · u · max(1, |xₘ| + r_x) for u = 2⁻⁵³.
///
/// Invariant: the bounds are those of `middle` and `radius`, rounded up. Established by [`StepArgument::new`].
#[derive(Clone, Copy)]
struct StepArgument {
    middle: f64,
    radius: UpperBound,
    keep: UpperBound,
    take: UpperBound,
    rounding: UpperBound,
}

impl StepArgument {
    /// The argument `middle` ± `radius` with its bounds.
    ///
    /// # Preconditions
    /// `middle` is finite.
    fn new((middle, radius): (f64, UpperBound)) -> Self {
        let take = UpperBound::new(middle.abs()) + radius;
        let reach = UpperBound::new(1.0).larger(take);
        Self {
            middle,
            radius,
            keep: UpperBound::apart(1.0, middle) + radius,
            take,
            rounding: UpperBound::new(STEP_ROUNDINGS * f64::EPSILON / 2.0) * reach,
        }
    }
}

/// One step of [`blossoms_around`]: p (1 − x) + q x on the middles, and the bound of what the radii, the width of the
/// argument and the roundings add.
fn step_around((p, rp): Around, (q, rq): Around, x: StepArgument) -> Around {
    // The magnitude of a coefficient, bounded from above by its coordinates as they stand.
    let size = |p: &[f64; 3]| {
        p.iter()
            .fold(UpperBound::ZERO, |m, c| m.larger(UpperBound::new(c.abs())))
    };
    let middle = std::array::from_fn(|d| p[d] + (q[d] - p[d]) * x.middle);
    let spread = (0..3).fold(UpperBound::ZERO, |m, d| m.larger(UpperBound::apart(q[d], p[d])));
    let radius = x.keep * rp
        + x.take * rq
        + x.radius * spread
        + x.rounding * (size(&p) + size(&q))
        + UpperBound::new(STEP_UNDERFLOW);
    (middle, radius)
}

/// The roundings of one step a + (b − a) x of de Casteljau at a number x of any size, in units of
/// u · max(1, |x|) (|a| + |b|) for u = 2⁻⁵³: the difference errs by u |b − a|, the product by u |(b − a) x| and the
/// sum by u |a + (b − a) x|, together at most u |a| + 4u |b − a| |x| to the first order, five with the second order.
/// Follows from the step ([`blossoms_around`]).
const STEP_ROUNDINGS: f64 = 5.0;

/// An absolute bound of what the subnormal numbers add to one step of [`blossoms_around`]: up to three halves
/// of the least subnormal number, 2⁻¹⁰⁷⁴, below twice it. Follows from the format.
const STEP_UNDERFLOW: f64 = 2.0 * f64::MIN_POSITIVE * f64::EPSILON;

/// All restricted coefficients in interval arithmetic. Blossom
/// symmetry permits evaluating their arguments in any order. Divide
/// the coefficients evenly to share steps at both endpoints.
///
/// # Preconditions
/// Nonempty controls of one polynomial, at most N in number.
///
/// # Cost
/// O(n²) blends, one fixed scratch row and logarithmic recursion depth.
pub(crate) fn controls_at<T: Copy, S: Copy, const N: usize>(
    controls: &[T],
    ends: (S, S),
    out: &mut [T; N],
    blend: impl Fn(T, T, S) -> T,
) {
    blossom_row::<N, _, _>(controls, ends, out, blend, |n| n.div_ceil(2));
}

/// After a split at coefficient m, each blossom in the first group
/// has at least n + 1 − m arguments a. Those in the second group
/// have at least m arguments b. Evaluate each common prefix once.
/// The remaining two polygons fit into the original row together.
///
/// # Preconditions
/// Both rows hold the nonempty list of controls. For degree n > 0
/// the split must be in 1..=n so both subproblems are smaller.
fn blossom_row<const N: usize, T: Copy, S: Copy>(
    controls: &[T],
    ends: (S, S),
    out: &mut [T],
    blend: impl Fn(T, T, S) -> T,
    split: impl Fn(usize) -> usize,
) {
    fn visit<T: Copy, S: Copy>(
        out: &mut [T],
        scratch: &mut [T],
        (a, b): (S, S),
        blend: &impl Fn(T, T, S) -> T,
        split: &impl Fn(usize) -> usize,
    ) {
        let n = out.len() - 1;
        if n == 0 {
            return;
        }
        let m = split(n);
        let other = n + 1 - m;
        scratch[..=n].copy_from_slice(out);
        for i in (m..=n).rev() {
            blossom_step(&mut out[..=i], a, blend);
        }
        for i in (other..=n).rev() {
            blossom_step(&mut scratch[..=i], b, blend);
        }
        out[m..].copy_from_slice(&scratch[..other]);
        visit(&mut out[..m], scratch, (a, b), blend, split);
        visit(&mut out[m..], scratch, (a, b), blend, split);
    }
    let out = &mut out[..controls.len()];
    out.copy_from_slice(controls);
    let mut scratch = [controls[0]; N];
    visit(out, &mut scratch, ends, &blend, &split);
}

/// Apply one local argument of a blossom. The last slot is released.
fn blossom_step<T: Copy, S: Copy>(values: &mut [T], t: S, blend: impl Fn(T, T, S) -> T) {
    for i in 0..values.len() - 1 {
        values[i] = blend(values[i], values[i + 1], t);
    }
}

/// De Casteljau at independent local arguments, in the arithmetic of the controls or of enclosures.
pub(crate) fn blossom_on<T: Copy, S: Copy>(
    controls: &[T],
    args: impl ExactSizeIterator<Item = S>,
    blend: impl Fn(T, T, S) -> T,
) -> T {
    let n = args.len();
    assert_eq!(n + 1, controls.len(), "a blossom takes one argument per degree");
    let mut b = [controls[0]; SEGMENT_CAPACITY];
    b[..controls.len()].copy_from_slice(controls);
    for (level, t) in args.enumerate() {
        blossom_step(&mut b[..=n - level], t, &blend);
    }
    b[0]
}

impl<P: VectorSpace> Segment<P> {
    /// The polynomial piece of `degree` over [t0, t1] with the Bernstein coefficients `points`, not rational.
    ///
    /// # Preconditions
    /// `points` has degree + 1 entries, degree < [`SEGMENT_CAPACITY`].
    pub fn polynomial(t0: f64, t1: f64, points: &[P]) -> Segment<P> {
        assert!(
            !points.is_empty() && points.len() <= SEGMENT_CAPACITY,
            "a segment has 1 to {SEGMENT_CAPACITY} coefficients, got {}",
            points.len()
        );
        let mut s = Segment::empty(points.len() - 1, t0, t1, false);
        s.points[..points.len()].copy_from_slice(points);
        s
    }

    /// A piece of `degree` over [t0, t1] with zero points and unit weights, to be filled by its creator.
    pub(crate) fn empty(degree: usize, t0: f64, t1: f64, rational: bool) -> Segment<P> {
        assert!(
            degree < SEGMENT_CAPACITY,
            "a segment has a degree below {SEGMENT_CAPACITY}, got {degree}"
        );
        Segment {
            degree,
            t0,
            t1,
            points: [P::ZERO; SEGMENT_CAPACITY],
            weights: [1.0; SEGMENT_CAPACITY],
            rational,
        }
    }

    /// The knot interval [knot(span), knot(span + 1)] of a B-spline with the control points of index span − p to span
    /// (read by `point`, homogeneous for a rational one with `weight`), extracted to Bernstein form: coefficient k is
    /// the blossom at (a, …, a, b, …, b) with k times b, computed with de Boor's scheme with a varying argument per
    /// level (Piegl–Tiller, The NURBS Book, ch. 5). The levels with the argument a come first, so every coefficient
    /// shares them with those of fewer times a: they are computed once for all.
    ///
    /// # Preconditions
    /// `span` is a knot interval of positive width of the range of `knots`; `weight` is 1 for every index where the
    /// piece is not rational (it is not read then: de Boor's scheme keeps ones as they are).
    ///
    /// # Cost
    /// One read of each control point and weight and of the 2p knots around the interval; O(p³) steps of de Boor's scheme, about two thirds of those of p + 1
    /// blossoms evaluated one by one; no allocation.
    pub fn extracted(
        knots: &KnotVector,
        span: usize,
        point: impl Fn(isize) -> P,
        weight: impl Fn(isize) -> f64,
        rational: bool,
    ) -> Segment<P> {
        let p = knots.degree();
        let s = span as isize;
        // The knots the levels read, knot(span − p + 1) to knot(span + p); the ends of the interval in their middle.
        let near = knots.around(span);
        let (a, b) = (near[p - 1], near[p]);
        let mut seg = Segment::empty(p, a, b, rational);
        // The control points and weights of the interval, after the levels with the argument a taken so far.
        let mut points = [P::ZERO; MAX_NURBS_DEGREE + 1];
        let mut weights = [1.0; MAX_NURBS_DEGREE + 1];
        for r in 0..=p {
            let i = s - p as isize + r as isize;
            points[r] = point(i);
            if rational {
                weights[r] = weight(i);
            }
        }
        // Level j of de Boor's scheme with the argument x, on the entries j to p.
        let level = |d: &mut [P; MAX_NURBS_DEGREE + 1], w: &mut [f64; MAX_NURBS_DEGREE + 1], j: usize, x: f64| {
            for r in (j..=p).rev() {
                // knot(span − p + r) and knot(span + 1 + r − j).
                let (lo, hi) = (near[r - 1], near[p + r - j]);
                let alpha = (x - lo) / (hi - lo);
                d[r] = d[r - 1] * (1.0 - alpha) + d[r] * alpha;
                if rational {
                    w[r] = w[r - 1] * (1.0 - alpha) + w[r] * alpha;
                }
            }
        };
        // After `taken` levels with a, the remaining levels with b give coefficient p − taken.
        for taken in 0..=p {
            let (mut d, mut w) = (points, weights);
            for j in taken + 1..=p {
                level(&mut d, &mut w, j, b);
            }
            seg.points[p - taken] = d[p];
            seg.weights[p - taken] = w[p];
            if taken < p {
                level(&mut points, &mut weights, taken + 1, a);
            }
        }
        seg
    }

    /// The Hermite interpolation over [t0, t1]: the piece of the odd degree n = 2m + 1 that has the value and the first m
    /// derivatives by t `start` at t0 and `end` at t1, with m + 1 the length of both. Pieces that share these at a
    /// break join C^m there. From the forward differences of the Bézier points at an end, Δᵏb₀ = (n − k)! / n! · hᵏ ·
    /// D_k with h = t1 − t0: b_j = Σ_{k ≤ j} binom(j, k) · Δᵏb₀ for j ≤ m, and b_{n−j} alike from the other end with
    /// the signs of the odd derivatives turned. Degree 5 (value and two derivatives) is the quintic of the pieces of a
    /// traced curve ([`crate::hermite_points`]), degree 7 the septic that also meets the third derivative.
    ///
    /// # Preconditions
    /// `start` and `end` have the same length m + 1 ≥ 1, with 2m + 1 < [`SEGMENT_CAPACITY`]; t0 < t1.
    ///
    /// # Cost
    /// O(m²) operations on P, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Segment;
    ///
    /// // The cubic with the values 0 and 1 and the slopes 0 at both ends of [0, 2]: smoothstep, 1/2 in the middle.
    /// let cubic = Segment::hermite(0.0, 2.0, &[0.0, 0.0], &[1.0, 0.0]);
    /// assert!((cubic.value(1.0) - 0.5).abs() < 1e-15);
    /// ```
    pub fn hermite(t0: f64, t1: f64, start: &[P], end: &[P]) -> Segment<P> {
        assert!(
            !start.is_empty() && start.len() == end.len() && 2 * start.len() <= SEGMENT_CAPACITY,
            "a Hermite piece has as many derivatives at both ends and a degree below {SEGMENT_CAPACITY}, got {} and {}",
            start.len(),
            end.len()
        );
        let m = start.len() - 1;
        let n = 2 * m + 1;
        let h = t1 - t0;
        let mut piece = Segment::empty(n, t0, t1, false);
        hermite_controls(h, start, end, &mut piece.points[..=n], P::ZERO, |p, q, factor| {
            p + q * factor
        });
        piece
    }

    /// The same polynomial in Bernstein form over [a, b], which may reach beyond [t0, t1], where the polynomial
    /// continues: Bézier point k is the blossom at a taken degree − k times and b taken k times ([`Segment::blossom`]).
    /// Over a part of [t0, t1] it is the piece [`Segment::subdivided`] cuts.
    ///
    /// # Preconditions
    /// The piece is not rational; a < b.
    ///
    /// # Cost
    /// O(degree³), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Segment;
    ///
    /// // The parabola t² over [0, 1], continued over [−1, 2]: the same values.
    /// let parabola = Segment::polynomial(0.0, 1.0, &[0.0, 0.0, 1.0]);
    /// let wider = parabola.continued_over(-1.0, 2.0);
    /// assert!((wider.value(1.5) - 2.25).abs() < 1e-14 && (wider.value(-1.0) - 1.0).abs() < 1e-14);
    /// ```
    pub fn continued_over(&self, a: f64, b: f64) -> Segment<P> {
        let mut piece = Segment::empty(self.degree, a, b, false);
        assert!(!self.rational, "continuing Bernstein coefficients needs a polynomial");
        continued_controls(
            (self.t0, self.t1),
            &self.points[..=self.degree],
            (a, b),
            &mut piece.points,
            Self::affine_control,
        );
        piece
    }

    /// The degree of the piece.
    ///
    /// # Cost
    /// O(1).
    pub fn degree(&self) -> usize {
        self.degree
    }

    /// The blossom of the piece at `args`, one argument per degree: de Casteljau with the local parameter of one
    /// argument per level. At (t, …, t) it is the point at t; at the knots after the first of a control point of a
    /// B-spline that has this polynomial over one of its intervals around that point, it is that control point (the
    /// dual functional of the basis). Arguments outside [t0, t1] continue the polynomial.
    ///
    /// # Preconditions
    /// The piece is not rational; `args` has `degree` entries.
    ///
    /// # Cost
    /// O(degree²), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Segment;
    ///
    /// // The parabola t² over [0, 1], Bernstein coefficients 0, 0, 1: its blossom is s·t.
    /// let parabola = Segment::polynomial(0.0, 1.0, &[0.0, 0.0, 1.0]);
    /// assert!((parabola.blossom(&[0.5, 0.5]) - 0.25).abs() < 1e-15);
    /// assert!((parabola.blossom(&[2.0, 3.0]) - 6.0).abs() < 1e-14);
    /// ```
    pub fn blossom(&self, args: &[f64]) -> P {
        assert!(
            !self.rational,
            "the blossom of a rational piece is that of its homogeneous form"
        );
        let local = args.iter().map(|&x| (x - self.t0) / (self.t1 - self.t0));
        blossom_on(&self.points[..=self.degree], local, Self::affine_control)
    }

    /// One step of the blossom on the original control points.
    fn affine_control(x: P, y: P, t: f64) -> P {
        x * (1.0 - t) + y * t
    }

    /// The same piece one degree higher: Q₀ = P₀, Qᵢ = i/(n + 1)·Pᵢ₋₁ + (1 − i/(n + 1))·Pᵢ, Qₙ₊₁ = Pₙ for the degree n,
    /// the weights alike (homogeneous points stay homogeneous).
    ///
    /// # Preconditions
    /// degree + 2 ≤ [`SEGMENT_CAPACITY`].
    ///
    /// # Cost
    /// O(degree), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Segment;
    ///
    /// // The line from 1 to 3, raised to a parabola: the same values.
    /// let line = Segment::polynomial(0.0, 1.0, &[1.0, 3.0]);
    /// let raised = line.elevated();
    /// assert!((raised.value(0.25) - line.value(0.25)).abs() < 1e-15);
    /// assert!((raised.blossom(&[0.0, 1.0]) - 2.0).abs() < 1e-15);
    /// ```
    pub fn elevated(&self) -> Segment<P> {
        let n = self.degree;
        assert!(
            n + 2 <= SEGMENT_CAPACITY,
            "a segment of degree {n} raised needs {} places",
            n + 2
        );
        let mut raised = Segment::empty(n + 1, self.t0, self.t1, self.rational);
        bernstein_elevate(&self.points[..=n], &mut raised.points[..=n + 1]);
        bernstein_elevate(&self.weights[..=n], &mut raised.weights[..=n + 1]);
        raised
    }

    /// The same piece over [a, b] ⊆ [t0, t1], with de Casteljau: split at a, keep the right part, split it at b, keep
    /// the left part.
    pub fn subdivided(&self, a: f64, b: f64) -> Segment<P> {
        let mut s = *self;
        let n = self.degree;
        let weighted = if self.rational { n + 1 } else { 0 };
        cut_coefficients(
            &mut s.points[..=n],
            &mut s.weights[..weighted],
            1,
            (self.t0, self.t1),
            (a, b),
        );
        s.t0 = a;
        s.t1 = b;
        s
    }

    /// True if the piece has weights other than 1.
    pub fn is_rational(&self) -> bool {
        self.rational
    }

    /// The range [t0, t1] of the parameter the piece is in Bernstein form over.
    pub fn range(&self) -> (f64, f64) {
        (self.t0, self.t1)
    }

    /// The same piece over the range moved by `by`: the point at t + `by` is the point of this piece at t, as a piece
    /// of a periodic curve stands for the same piece a period on.
    pub fn moved(&self, by: f64) -> Segment<P> {
        Segment {
            t0: self.t0 + by,
            t1: self.t1 + by,
            ..*self
        }
    }

    /// The projected points P = H / w: the curve lies in their convex hull.
    pub fn hull(&self) -> impl Iterator<Item = P> + Clone + '_ {
        (0..=self.degree).map(|k| {
            if self.rational {
                self.points[k] * (1.0 / self.weights[k])
            } else {
                self.points[k]
            }
        })
    }

    /// A bound of the speed |C′| over the piece in the seminorm `norm` (the length for a curve in space, the absolute
    /// value of one coordinate for a bound per coordinate of the parameter plane): [`speed_bound`] about the centroid
    /// of the projected points. For a piece that is not rational that is degree / (t1 − t0) · max |P_{k+1} − P_k|, the
    /// hull of the hodograph, the bound of the same piece rational with all weights 1.
    ///
    /// Conservative for the coefficients as they are stored; their rounding moves the bound by about degree · ε · |P|
    /// / (t1 − t0), so the bound times the reach of a cell as wide as the piece by about the rounding of the points
    /// themselves, below which no exclusion of a zero decides anyway.
    ///
    /// # Cost
    /// O(degree), no allocation.
    pub fn derivative_bound(&self, norm: impl Fn(P) -> f64) -> f64 {
        let n = self.degree;
        let centre = self.hull().fold(P::ZERO, |sum, p| sum + p) * (1.0 / (n + 1) as f64);
        let radius = largest_exact(
            self.hull().map(|p| norm(p - centre)),
            0.0,
            "distances of one piece, the largest of which bounds it; a tie changes nothing",
        );
        let lightest = smallest_exact(
            self.weights[..=n].iter().copied(),
            f64::INFINITY,
            "weights of one piece, the lightest of which bounds it; a tie changes nothing",
        );
        let (mut centred, mut weight_change) = (0.0_f64, 0.0_f64);
        for k in 0..n {
            let dw = self.weights[k + 1] - self.weights[k];
            centred = larger_exact(
                centred,
                norm(self.points[k + 1] - self.points[k] - centre * dw),
                "differences of one piece, the largest of which bounds it; a tie changes nothing",
            );
            weight_change = larger_exact(
                weight_change,
                dw.abs(),
                "differences of one piece, the largest of which bounds it; a tie changes nothing",
            );
        }
        speed_bound(n, self.t0, self.t1, centred, weight_change, radius, lightest)
    }

    /// The derivative of a piece that is not rational, as a piece of degree − 1 over the same range (its hodograph):
    /// the Bernstein coefficients degree / (t1 − t0) · (P_{k+1} − P_k). A piece of degree 0 has the zero piece of
    /// degree 0. Its [`Segment::derivative_bound`] bounds the second derivative of this piece.
    ///
    /// # Preconditions
    /// The piece is not rational; t0 < t1.
    ///
    /// # Cost
    /// O(degree), no allocation.
    pub fn hodograph(&self) -> Segment<P> {
        assert!(!self.rational, "the hodograph is that of a piece that is not rational");
        assert!(
            compare_exact(
                self.t0,
                self.t1,
                "the ends of a piece as given, checked as the precondition"
            ) == Ordering::Less,
            "a hodograph needs a piece of positive width, got [{}, {}]",
            self.t0,
            self.t1
        );
        let n = self.degree;
        let mut s = Segment::empty(n.saturating_sub(1), self.t0, self.t1, false);
        let scale = n as f64 / (self.t1 - self.t0);
        for (slot, w) in s.points.iter_mut().zip(self.points[..=n].windows(2)) {
            *slot = (w[1] - w[0]) * scale;
        }
        s
    }

    /// The point at t and the derivative there of a piece that is not rational, by de Casteljau
    /// ([`bernstein_value_and_slope`] at the local parameter, its slope over the width).
    ///
    /// # Preconditions
    /// The piece is not rational; t0 < t1.
    ///
    /// # Cost
    /// O(degree²), no allocation.
    pub fn value_and_derivative(&self, t: f64) -> (P, P) {
        assert!(
            !self.rational,
            "the derivative by de Casteljau is that of a piece that is not rational"
        );
        let width = self.t1 - self.t0;
        let (value, slope) = bernstein_value_and_slope(&self.points[..=self.degree], (t - self.t0) / width);
        (value, slope * (1.0 / width))
    }

    /// The point at t, also of a rational piece: de Casteljau on the homogeneous points and on the weights at the
    /// local parameter, projected. Also beyond [t0, t1], where the polynomial continues.
    ///
    /// # Preconditions
    /// t0 < t1.
    ///
    /// # Cost
    /// O(degree²), no allocation.
    pub fn value(&self, t: f64) -> P {
        let x = (t - self.t0) / (self.t1 - self.t0);
        let (point, _) = bernstein_value_and_slope(&self.points[..=self.degree], x);
        if !self.rational {
            return point;
        }
        let (weight, _) = bernstein_value_and_slope(&self.weights[..=self.degree], x);
        point * (1.0 / weight)
    }

    /// The coefficients of a numerator of the derivative, without constant positive factors: not rational P_{k+1} −
    /// P_k (degree − 1); rational w · H′ − w′ · H of degree 2 · degree − 1, with the product of Bernstein polynomials.
    /// The derivative is a sum of them with non-negative weights times a positive factor.
    pub fn derivative_coefficients(&self) -> ([P; SEGMENT_CAPACITY], usize) {
        let a = self.degree;
        let mut out = [P::ZERO; SEGMENT_CAPACITY];
        if a == 0 {
            return (out, 0);
        }
        if !self.rational {
            for (slot, w) in out.iter_mut().zip(self.points[..=a].windows(2)) {
                *slot = w[1] - w[0];
            }
            return (out, a);
        }
        // w (degree a) times H′ (degree a − 1) minus w′ (degree a − 1) times H (degree a): degree 2a − 1.
        let n = 2 * a - 1;
        for i in 0..=a {
            for j in 0..a {
                let factor = binomial(a, i) * binomial(a - 1, j) / binomial(n, i + j);
                let h_prime = self.points[j + 1] - self.points[j];
                let w_prime = self.weights[j + 1] - self.weights[j];
                out[i + j] = out[i + j] + (h_prime * self.weights[i] - self.points[i] * w_prime) * factor;
            }
        }
        (out, n + 1)
    }
}

impl<P: InnerProductSpace> Segment<P> {
    /// Where the regularity of the piece (its derivative vanishes nowhere over [t0, t1]) stays unproven: none where the
    /// coefficients of the numerator of its derivative ([`Segment::derivative_coefficients`]) are all non-zero and lie
    /// in a cone below π/2, or both halves are regular, down to [`crate::REGULARITY_MAX_DEPTH`] halvings; otherwise the
    /// middle of the first part that stays unproven. A zero coefficient fails even where the others form a cone: at an
    /// end of the piece it alone carries the derivative, which vanishes there (a cusp at a boundary of halving). So does
    /// one no longer than the rounding of the halvings ([`Segment::coefficient_noise`]), which stands for a zero as
    /// well: a curve that turns back on itself has no direction there, however it lies in space. A turn whose sides lie
    /// apart has one all the way round, however close they are, and counts as regular.
    ///
    /// # Returns
    /// None where the piece is proven regular; else the middle of the first part, in the parameter of the piece, whose
    /// regularity stays unproven.
    ///
    /// # Cost
    /// The cone of the coefficients of the derivative, O(degree); halving only where the derivative turns by almost
    /// π/2 within the piece.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Segment;
    /// use pm_numerics::Vec2;
    ///
    /// // A quadratic that runs out and back: its derivative vanishes at the middle.
    /// let back = Segment::polynomial(0.0, 2.0, &[Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)]);
    /// assert!(back.unproven_regularity().is_some());
    /// let on = Segment::polynomial(0.0, 2.0, &[Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.1), Vec2::new(2.0, 0.0)]);
    /// assert_eq!(on.unproven_regularity(), None);
    /// ```
    pub fn unproven_regularity(&self) -> Option<f64> {
        self.unproven_below(0, self.coefficient_noise())
    }

    /// Whether the piece as it is, without halving, is proven regular: the coefficients of the numerator of its
    /// derivative are all longer than `missing`, and lie in a cone below π/2, known within `noise`
    /// ([`coefficient_cone_within`]). Both are bounds of the rounding of a coefficient, asked of its length and of its
    /// direction: a coefficient no longer than its rounding may stand for one of length 0, which has no direction.
    fn regular_as_it_is(&self, missing: f64, noise: f64) -> bool {
        let (coefficients, n) = self.derivative_coefficients();
        let all_present = coefficients[..n].iter().all(|c| {
            compare_exact(
                sqrt(c.dot(*c)),
                missing,
                "a length against the bound of its rounding: up to it the coefficient may be 0",
            ) == Ordering::Greater
        });
        all_present && coefficient_cone_within(coefficients[..n].iter().copied(), noise).is_some()
    }

    /// A bound of the rounding that one halving adds to a coefficient of the numerator of the derivative of a piece, in
    /// the unit of the coefficients. A halving is a cut ([`CUT_ROUNDINGS`]): it errs a control point by at most
    /// 2 (n − 1) · `CUT_ROUNDINGS` · ε / 2 times the largest magnitude of a control point on the way, which the convex
    /// combinations keep within that of the piece; a coefficient is the difference of two such points, in a rational
    /// piece of products of them with weights, so the scale is the largest control point (homogeneous) times the
    /// largest weight.
    ///
    /// # Cost
    /// O(degree), no allocation.
    fn coefficient_noise(&self) -> f64 {
        let n = self.degree + 1;
        let points = largest_exact(
            self.points[..n].iter().map(|p| sqrt(p.dot(*p))),
            0.0,
            "magnitudes of the control points of a piece, the largest of which scales its rounding",
        );
        let weights = match self.rational {
            true => largest_exact(
                self.weights[..n].iter().copied(),
                0.0,
                "weights of a piece, the largest of which scales its rounding",
            ),
            false => 1.0,
        };
        let per_halving = (self.degree.saturating_sub(1)) as f64 * CUT_ROUNDINGS * f64::EPSILON;
        2.0 * per_halving * points * weights
    }

    /// [`Segment::unproven_regularity`] of a piece `depth` halvings deep, each of which adds at most `noise` to the
    /// rounding of its coefficients.
    fn unproven_below(&self, depth: usize, noise: f64) -> Option<f64> {
        if self.regular_as_it_is(depth as f64 * noise, 0.0) {
            return None;
        }
        let middle = (self.t0 + self.t1) / 2.0;
        if depth == crate::nurbs::REGULARITY_MAX_DEPTH {
            return Some(middle);
        }
        self.subdivided(self.t0, middle)
            .unproven_below(depth + 1, noise)
            .or_else(|| self.subdivided(middle, self.t1).unproven_below(depth + 1, noise))
    }

    /// Whether the derivative of a polynomial piece vanishes somewhere once its control points are moved by up to about
    /// `apart` each: where the piece turns back on itself with its two sides no further from each other than that, or
    /// all but stands still. A curve whose points are known within `apart` alone may have a cusp there, although as it is
    /// it has a direction everywhere ([`Segment::unproven_regularity`]).
    ///
    /// The coefficients of the derivative are the differences of neighbouring control points, which such a move changes
    /// by up to 2 · `apart`, and with them every value of the derivative: it vanishes where it comes that near to zero
    /// ([`Segment::comes_near_zero`]).
    ///
    /// # Preconditions
    /// The piece is polynomial; `apart` > 0.
    ///
    /// # Cost
    /// That of [`Segment::comes_near_zero`] for the derivative: O(degree) where the piece turns nowhere sharply.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Segment;
    /// use pm_numerics::Vec2;
    ///
    /// // Out and back again, with the way back 10⁻⁸ beside the way out.
    /// let hairpin = Segment::polynomial(0.0, 1.0, &[Vec2::new(0.0, 0.0), Vec2::new(40.0, 0.0), Vec2::new(20.0, 1e-8)]);
    /// assert_eq!(hairpin.unproven_regularity(), None);
    /// assert!(hairpin.stands_still_within(1e-6));
    /// assert!(!hairpin.stands_still_within(1e-10));
    /// ```
    pub fn stands_still_within(&self, apart: f64) -> bool {
        assert!(
            !self.rational,
            "the coefficients of a polynomial piece are differences of its control points"
        );
        assert!(
            compare_exact(apart, 0.0, "a bound as given, checked as the precondition") == Ordering::Greater,
            "a piece stands still within a distance above 0, got {apart}"
        );
        let (coefficients, n) = self.derivative_coefficients();
        // The derivative of a point is zero.
        n == 0
            || Segment::polynomial(0.0, 1.0, &coefficients[..n]).comes_near_zero(2.0 * apart, self.coefficient_noise())
    }

    /// Whether a value of a polynomial piece lies within `near` of zero, up to `rounding`: a least distance between
    /// `near` and `near` + `rounding` may be told either way.
    ///
    /// 1. It does if the value at an end of the piece does, the first or the last coefficient.
    /// 2. It does not if all coefficients lie farther than `near` along one direction, that of their sum: every value
    ///    is a mean of them.
    /// 3. Otherwise both halves are asked. Their coefficients are means of those of the piece, so nothing cancels, and
    ///    come together with every halving; once they lie within `rounding` of each other, 1 or 2 holds.
    ///
    /// # Preconditions
    /// The piece is polynomial; `near` > 0; `rounding` is some roundings of the coefficients, 0 only for a constant.
    ///
    /// # Cost
    /// O(degree) for a piece that keeps to one side of zero; per place where it comes near zero without coming within
    /// `near` up to log₂(largest coefficient / `rounding`) halvings of one or two parts, O(degree²) each.
    fn comes_near_zero(&self, near: f64, rounding: f64) -> bool {
        let coefficients = &self.points[..=self.degree];
        let is_beyond = |length: f64, bound: f64| {
            compare_exact(
                length,
                bound,
                "a length against a bound, which is one up to its rounding by the contract of this function",
            ) == Ordering::Greater
        };
        let ends = [coefficients[0], coefficients[self.degree]];
        if ends.iter().any(|end| !is_beyond(sqrt(end.dot(*end)), near + rounding)) {
            return true;
        }
        if self.degree == 0 {
            return false;
        }
        let sum = coefficients.iter().fold(P::ZERO, |sum, &c| sum + c);
        let length = sqrt(sum.dot(sum));
        if coefficients.iter().all(|c| is_beyond(c.dot(sum), near * length)) {
            return false;
        }
        self.subdivided(0.0, 0.5).over_unit().comes_near_zero(near, rounding)
            || self.subdivided(0.5, 1.0).over_unit().comes_near_zero(near, rounding)
    }

    /// The same piece over the parameters [0, 1], whose middle is exact however often it is halved.
    fn over_unit(self) -> Segment<P> {
        Segment {
            t0: 0.0,
            t1: 1.0,
            ..self
        }
    }

    /// Every part of the piece whose regularity stays unproven ([`Segment::unproven_regularity`] finds the first),
    /// each the run of the parts [`crate::REGULARITY_MAX_DEPTH`] halvings deep that touch one another, as (start,
    /// end) in the parameter of the piece, ascending: the places where the derivative vanishes or turns by about π
    /// within a part of the width of the last halving, e.g. the turn of a curve that runs out and back. The
    /// coefficients are taken as they are known, within their rounding ([`Segment::coefficient_noise`]): a derivative
    /// that vanishes at a place the halving meets exactly is found, where a rounded zero would count as a direction.
    ///
    /// # Cost
    /// As [`Segment::unproven_regularity`], every branch that stays unproven instead of the first.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Segment;
    /// use pm_numerics::Vec2;
    ///
    /// // A quadratic that runs out and back turns at its middle, within one part of the last halving.
    /// let back = Segment::polynomial(0.0, 2.0, &[Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)]);
    /// let [(from, to)] = back.unproven_parts()[..] else { panic!("one turn") };
    /// assert!(from <= 1.0 && 1.0 <= to && to - from < 1e-2);
    /// ```
    pub fn unproven_parts(&self) -> Vec<(f64, f64)> {
        let mut parts: Vec<(f64, f64)> = Vec::new();
        let noise = crate::nurbs::REGULARITY_MAX_DEPTH as f64 * self.coefficient_noise();
        self.collect_unproven(0, noise, &mut parts);
        parts
    }

    /// Adds the unproven parts of a piece `depth` halvings deep to `parts`, a part that starts where the last one
    /// ends joined to it; the coefficients are known within `noise`.
    fn collect_unproven(&self, depth: usize, noise: f64, parts: &mut Vec<(f64, f64)>) {
        if self.regular_as_it_is(0.0, noise) {
            return;
        }
        if depth == crate::nurbs::REGULARITY_MAX_DEPTH {
            match parts.last_mut() {
                Some(last)
                    if equal_exact(
                        &last.1,
                        &self.t0,
                        "the end of a part and the start of the next, both the middle of one halving",
                    ) =>
                {
                    last.1 = self.t1;
                }
                _ => parts.push((self.t0, self.t1)),
            }
            return;
        }
        let middle = (self.t0 + self.t1) / 2.0;
        self.subdivided(self.t0, middle)
            .collect_unproven(depth + 1, noise, parts);
        self.subdivided(middle, self.t1)
            .collect_unproven(depth + 1, noise, parts);
    }
}

/// The Bernstein coefficients of a polynomial and its first K − 1 derivatives over one part of its parameter, computed
/// on numbers, with one bound per order: the exact coefficients lie within `radius[k]` of `points[k]` in every
/// coordinate ([`PartControls::over`]). `count` of them belong to the polynomial itself, one fewer to each derivative,
/// down to one.
struct PartControls<const K: usize, const P: usize> {
    points: [[[f64; 3]; P]; K],
    radius: [UpperBound; K],
    count: usize,
}

/// The roundings of a derived coefficient s (q − p), s the degree over the width, in units of u times its magnitude:
/// the difference one, the width one and the factor by it one, their product one, four, and one more for the second
/// order and for the magnitude as computed. Follows from the steps in [`PartControls::over`].
const DERIVATION_ROUNDINGS: f64 = 5.0;

/// The roundings of one step a + (b − a) x at an argument x that is itself computed, as the fraction (t − t₀) / (t₁ −
/// t₀), in units of u · max(1, |x|) (|a| + |b|): [`STEP_ROUNDINGS`] at the number x, and three of x itself with one for
/// the second order, which move the step by 4u |x| |b − a|. Follows from the step.
const FRACTION_STEP_ROUNDINGS: f64 = STEP_ROUNDINGS + 4.0;

impl<const K: usize, const P: usize> PartControls<K, P> {
    /// The coefficients of the polynomial piece `piece` over `part`, which may reach beyond it. The derivatives are
    /// formed over the whole piece and then taken to the part by their blossoms, on numbers alone.
    ///
    /// The bound of an order, with M its largest coefficient over the piece: a derived coefficient carries what the two
    /// it is taken from carry, 2s E for the factor s, and its own roundings ([`DERIVATION_ROUNDINGS`]). A step at x
    /// takes a deviation E of both coefficients to at most g E, g = |1 − x| + |x|, which is 1 within the piece, and
    /// their magnitude likewise, and adds [`FRACTION_STEP_ROUNDINGS`] · u · max(1, |x|) · 2M. So after n steps with the
    /// larger g and |x| of both ends the deviation is at most gⁿ (E + n (2 · 9u · max(1, |x|) · M + the subnormal
    /// part)), the growth of the magnitude by the roundings themselves within [`CUT_GROWTH`]. Over the whole piece no
    /// step is taken.
    ///
    /// # Preconditions
    /// `piece` is polynomial with at most P coefficients, over a finite range of positive width; the ends of `part` are
    /// finite and ordered.
    ///
    /// # Cost
    /// O(K · degree²) steps on numbers, about ten operations on bounds per order, no allocation.
    fn over(piece: &Segment<Vec3>, part: (f64, f64)) -> Self {
        let count = piece.degree + 1;
        let width = piece.t1 - piece.t0;
        let at = |t: f64| (t - piece.t0) / width;
        let ends = [at(part.0), at(part.1)];
        let whole = is_whole((piece.t0, piece.t1), part);
        let widened = |x: UpperBound| x.scaled(1.0 + 2.0 * FRACTION_STEP_ROUNDINGS * UNIT_ROUNDOFF);
        let (mut reach, mut growth) = (UpperBound::new(1.0), UpperBound::new(1.0));
        for (t, x) in [(part.0, ends[0]), (part.1, ends[1])] {
            let size = widened(UpperBound::new(x.abs()));
            reach = reach.larger(size);
            // Within the piece both weights are positive and add up to one, exactly.
            let inside = compare_exact(t, piece.t0, "an end of a part against the piece") != Ordering::Less
                && compare_exact(t, piece.t1, "an end of a part against the piece") != Ordering::Greater;
            if !inside {
                growth = growth.larger(widened(UpperBound::apart(1.0, x)) + size);
            }
        }
        let step = UpperBound::new(2.0 * FRACTION_STEP_ROUNDINGS * UNIT_ROUNDOFF) * reach;
        let mut controls = [[0.0; 3]; P];
        for (slot, &p) in controls.iter_mut().zip(&piece.points[..count]) {
            *slot = p.coordinates();
        }
        let mut result = Self {
            points: [[[0.0; 3]; P]; K],
            radius: [UpperBound::ZERO; K],
            count,
        };
        let mut carried = UpperBound::ZERO;
        for k in 0..K {
            let n = result.count_of(k);
            if k > 0 {
                if k >= count {
                    // The derivatives above the degree vanish, exactly.
                    break;
                }
                let scale = n as f64 / width;
                for i in 0..n {
                    let (p, q) = (controls[i], controls[i + 1]);
                    controls[i] = std::array::from_fn(|d| (q[d] - p[d]) * scale);
                }
                carried =
                    carried.scaled(2.0) * UpperBound::new(scale).scaled(1.0 + DERIVATION_ROUNDINGS * UNIT_ROUNDOFF);
            }
            let largest = controls[..n]
                .iter()
                .flatten()
                .fold(UpperBound::ZERO, |m, c| m.larger(UpperBound::new(c.abs())));
            if k > 0 {
                carried =
                    carried + largest.scaled(DERIVATION_ROUNDINGS * UNIT_ROUNDOFF) + UpperBound::new(STEP_UNDERFLOW);
            }
            if whole || n == 1 {
                result.points[k] = controls;
                result.radius[k] = carried;
                continue;
            }
            let blend =
                |p: [f64; 3], q: [f64; 3], x: f64| -> [f64; 3] { std::array::from_fn(|d| p[d] + (q[d] - p[d]) * x) };
            let ends = (ends[0], ends[1]);
            blossom_row::<P, _, _>(&controls[..n], ends, &mut result.points[k][..n], blend, |n| {
                n.div_ceil(2)
            });
            let steps = UpperBound::new((n - 1) as f64);
            let added = steps * (step * largest.scaled(CUT_GROWTH) + UpperBound::new(STEP_UNDERFLOW));
            result.radius[k] = growth.power(n - 1) * (carried + added);
        }
        result
    }

    /// The number of coefficients of the derivative of order `k`.
    fn count_of(&self, k: usize) -> usize {
        self.count.saturating_sub(k).max(1)
    }

    /// The two sets of coefficients of order `k` as they are compared.
    fn against<'a>(&'a self, other: &'a Self, k: usize) -> ControlsOnPart<'a> {
        let n = self.count_of(k);
        ControlsOnPart {
            points: [&self.points[k][..n], &other.points[k][..n]],
            radii: [self.radius[k], other.radius[k]],
        }
    }
}

/// The Bernstein coefficients of one derivative of two polynomials of the same degree over the same part of their
/// parameter ([`Segment::compare_polynomial_controls_over`]): each polynomial there is a convex combination of its own
/// with the same weights as the other.
///
/// Invariant: the exact coefficients lie within `radii[i]` of `points[i]` in every coordinate, and both have as many.
pub struct ControlsOnPart<'a> {
    points: [&'a [[f64; 3]]; 2],
    radii: [UpperBound; 2],
}

impl ControlsOnPart<'_> {
    /// An upper bound of the distance of the two at corresponding parameters: the largest difference of two
    /// coefficients, the difference of the polynomials being the convex combination of these.
    ///
    /// # Cost
    /// O(degree) operations.
    pub fn distance(&self) -> UpperBound {
        let differences = self.points[0]
            .iter()
            .zip(self.points[1])
            .map(|(p, q)| std::array::from_fn::<_, 3, _>(|d| Range::point(UpperBound::apart(p[d], q[d]).value())));
        let radius = self.radii[0] + self.radii[1];
        UpperBound::longest_over(differences) + UpperBound::length_over([Range::point(radius.value()); 3])
    }

    /// Whether the dot product of the two is proven positive at every pair of parameters of the part, not only at
    /// corresponding ones: that of every pair of coefficients is.
    ///
    /// # Cost
    /// O(degree²) operations on numbers.
    pub fn point_the_same_way(&self) -> bool {
        // Each coordinate of a coefficient is at most `size`, exact ones included, so a product of two vectors errs by
        // the products of the radii with the sizes, and by its own roundings: three products and two sums, at most 5u
        // times the sum of three products of the sizes, with one for the second order.
        const DOT_ROUNDINGS: f64 = 6.0;
        let size = |i: usize| {
            let largest = self.points[i]
                .iter()
                .flatten()
                .fold(UpperBound::ZERO, |m, c| m.larger(UpperBound::new(c.abs())));
            largest + self.radii[i]
        };
        let [p, q] = [size(0), size(1)];
        let moved = self.radii[0] * q + self.radii[1] * p + (p * q).scaled(DOT_ROUNDINGS * UNIT_ROUNDOFF);
        let error = moved.scaled(3.0) + UpperBound::new(3.0 * STEP_UNDERFLOW);
        self.points[0].iter().all(|a| {
            self.points[1].iter().all(|b| {
                let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
                compare_exact(dot, error.value(), "a product against the bound of its error") == Ordering::Greater
            })
        })
    }
}

impl Segment<Vec3> {
    /// Compare two polynomials of the same degree and their first K − 1 derivatives over a part of their parameter by
    /// their Bernstein coefficients there. Uses the same parameter interval for both, including continuations.
    ///
    /// # Parameters
    /// - `other` supplies the second polynomial.
    /// - `part` is the closed interval for the comparison.
    /// - `visit` receives each order from 0 and the coefficients of both polynomials for it.
    ///
    /// # Returns
    /// Per derivative order, an upper bound on the separation at corresponding parameters
    /// ([`ControlsOnPart::distance`]).
    ///
    /// # Preconditions
    /// The degrees agree. Both pieces and `part` satisfy [`Self::polynomial_controls_over`].
    ///
    /// # Cost
    /// O(K · degree²) steps on numbers and O(K) operations on bounds per polynomial ([`PartControls::over`]), none of
    /// the steps for a polynomial whose piece is the part itself; fixed buffers on the stack, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Segment;
    /// use pm_numerics::Vec3;
    ///
    /// let a = Segment::polynomial(0.0, 1.0, &[Vec3::ZERO, Vec3::X]);
    /// let b = Segment::polynomial(1.0, 2.0, &[Vec3::X, Vec3::X * 2.0]);
    /// // These lines have the same continuation and slope on the common interval: what is left are the roundings.
    /// let [apart, turned] = a.compare_polynomial_controls_over::<2>(&b, (0.5, 1.5), |order, both| {
    ///     assert!(order == 0 || both.point_the_same_way());
    /// });
    /// assert!(apart.value() < 1e-13 && turned.value() < 1e-13);
    /// ```
    pub fn compare_polynomial_controls_over<const K: usize>(
        &self,
        other: &Self,
        part: (f64, f64),
        visit: impl FnMut(usize, ControlsOnPart<'_>),
    ) -> [UpperBound; K] {
        assert_eq!(
            self.degree, other.degree,
            "coefficient comparison requires the same degree"
        );
        // As in [`derivative_coefficient_ranges`]: the buffers of nearly every piece need only the places of a quintic.
        const QUINTIC_POINTS: usize = 6;
        if self.degree < QUINTIC_POINTS {
            self.compare_within::<K, QUINTIC_POINTS>(other, part, visit)
        } else {
            self.compare_within::<K, SEGMENT_CAPACITY>(other, part, visit)
        }
    }

    /// [`Self::compare_polynomial_controls_over`] with buffers of P places, at least as many as there are coefficients.
    fn compare_within<const K: usize, const P: usize>(
        &self,
        other: &Self,
        part: (f64, f64),
        mut visit: impl FnMut(usize, ControlsOnPart<'_>),
    ) -> [UpperBound; K] {
        let [p, q] = [self, other].map(|piece| {
            piece.assert_polynomial_over(part);
            PartControls::<K, P>::over(piece, part)
        });
        std::array::from_fn(|k| {
            let distance = p.against(&q, k).distance();
            visit(k, p.against(&q, k));
            distance
        })
    }

    /// Asserts the preconditions of [`Self::polynomial_controls_over`].
    fn assert_polynomial_over(&self, part: (f64, f64)) {
        assert!(!self.rational, "derivative polynomials require a polynomial piece");
        assert!(
            pm_numerics::is_finite_range(self.t0, self.t1)
                && compare_exact(self.t0, self.t1, "the two knots defining the piece") == Ordering::Less,
            "a derivative polynomial requires a finite span of positive width"
        );
        assert!(
            pm_numerics::is_finite_range(part.0, part.1),
            "the ends must be finite and ordered"
        );
    }

    /// Calls `visit` for orders 0 through K − 1 with enclosures of the Bernstein coefficients
    /// of the corresponding derivative on the exact parameter interval `part`. The polynomial
    /// may continue past either end. Derivatives are formed on the original span before
    /// evaluating the blossoms. Two polynomials on different spans thus have comparable
    /// coefficients on any common interval, even one narrower than a knot tolerance.
    ///
    /// # Parameters
    /// - `K` is the number of derivative orders, starting with the position.
    /// - `part` gives the start and end parameters.
    /// - `visit` receives each order and a borrowed slice of coordinate boxes.
    ///
    ///
    /// # Preconditions
    /// The piece is polynomial on a finite interval of positive width. The ends of `part`
    /// are finite and ordered. For a point the coefficients all enclose the value there.
    ///
    /// # Cost
    /// O(K · degree²) interval operations for the derivatives and O(K · degree²) steps on numbers with a radius for
    /// the blossoms ([`continued_controls_around`]), fixed buffers on the stack, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Segment;
    /// use pm_numerics::Vec3;
    ///
    /// let line = Segment::polynomial(0.0, 2.0, &[Vec3::ZERO, Vec3::X]);
    /// let mut orders = Vec::new();
    /// line.polynomial_controls_over::<2>((1.0, 3.0), |order, controls| {
    ///     orders.push(order);
    ///     // The x rate stays one half even beyond the end of the segment.
    ///     if order == 1 {
    ///         assert!(controls.iter().all(|p| p[0].lo() <= 0.5 && p[0].hi() >= 0.5));
    ///     }
    /// });
    /// assert_eq!(orders, [0, 1]);
    /// ```
    pub fn polynomial_controls_over<const K: usize>(
        &self,
        part: (f64, f64),
        mut visit: impl FnMut(usize, &[[Range; 3]]),
    ) {
        self.assert_polynomial_over(part);
        let domain = (self.t0, self.t1);
        let mut points = [[Range::point(0.0); 3]; SEGMENT_CAPACITY];
        for (slot, &p) in points.iter_mut().zip(&self.points[..=self.degree]) {
            *slot = ranges_of(p);
        }
        derivative_coefficient_ranges::<3, K>(&points[..=self.degree], domain, domain, |k, coefficients| {
            let mut out = [[Range::point(0.0); 3]; SEGMENT_CAPACITY];
            continued_controls_around(domain, coefficients, part, &mut out[..coefficients.len()]);
            visit(k, &out[..coefficients.len()]);
        });
    }

    /// Boxes of C⁽ᵏ⁾ over the part [a, b] of a piece that is not rational, for k = 0 … K − 1 (entry k): the hulls of the
    /// coefficients of its k-th hodograph cut to the part ([`derivative_coefficient_ranges`]), which hold the derivative
    /// there as convex combinations, rounded outward. The whole piece is derived before it is cut: the hodograph of a
    /// piece cut first to a narrow part divides the rounding of its cut by the width of the part once per order (the
    /// part of a piece beside a knot that a range takes in by a few ulps), the cut of the derived coefficients by
    /// nothing.
    ///
    /// # Preconditions
    /// The piece is not rational; t0 < t1; t0 ≤ a ≤ b ≤ t1; K ≥ 1.
    ///
    /// # Cost
    /// O(K · degree²) operations on ranges for the cuts, no allocation.
    pub(crate) fn derivative_boxes_over<const K: usize>(&self, part: (f64, f64)) -> [Box3; K] {
        assert!(
            !self.rational,
            "the boxes of the derivatives are those of a polynomial piece"
        );
        let n = self.degree;
        let points = self.point_ranges();
        let mut boxes = [Box3::empty(); K];
        derivative_coefficient_ranges::<3, K>(&points[..=n], (self.t0, self.t1), part, |k, coefficients| {
            boxes[k] = coefficients.iter().fold(Box3::empty(), |all, c| all.union(&box3(*c)));
        });
        boxes
    }

    /// The cone of the directions of C′ over the part [a, b] of a piece that is not rational: the cone of the corners
    /// of the boxes of the coefficients of its hodograph cut to the part ([`derivative_coefficient_ranges`]), of which
    /// the derivative there is a convex combination; no statement where they hold the origin. Derived before it is cut,
    /// as [`Segment::derivative_boxes_over`].
    ///
    /// # Preconditions
    /// The piece is not rational; t0 < t1; t0 ≤ a ≤ b ≤ t1.
    ///
    /// # Cost
    /// O(degree²) operations on ranges for the cut and a cone of eight corners per coefficient, no allocation.
    pub(crate) fn derivative_cone_over(&self, part: (f64, f64)) -> NormalCone {
        assert!(
            !self.rational,
            "the cone of the derivative is that of a polynomial piece"
        );
        let n = self.degree;
        let points = self.point_ranges();
        let mut cone = NormalCone::all();
        derivative_coefficient_ranges::<3, 2>(&points[..=n], (self.t0, self.t1), part, |k, coefficients| {
            if k == 1 {
                cone = cone_of(coefficients.iter().flat_map(|c| box3(*c).corners()));
            }
        });
        cone
    }
}

impl<P: VectorSpace> Segment<P> {
    /// The coordinates of the points of the piece (projected ones for a rational piece) as ranges, one number each, in
    /// the first `degree` + 1 places; 0 in the others.
    ///
    /// # Cost
    /// O(degree), no allocation.
    #[inline]
    fn point_ranges<const D: usize>(&self) -> [[Range; D]; SEGMENT_CAPACITY]
    where
        P: Coordinates<D>,
    {
        let mut ranges = [[Range::point(0.0); D]; SEGMENT_CAPACITY];
        for (slot, &p) in ranges.iter_mut().zip(&self.points[..=self.degree]) {
            *slot = ranges_of(p);
        }
        ranges
    }

    /// Bounds of |C⁽ᵏ⁾| over the part [a, b] of the piece for k = 0 … K − 1 (entry k) in each of M seminorms of the
    /// ranges of the coordinates of a vector (entry i of `norms`, which gives the largest over the vectors it gets, and
    /// of the result), the value moved by `shift`, all from one set of cuts. A piece that is not rational: the
    /// coefficients of its k-th hodograph cut to the part ([`derivative_coefficient_ranges`]), which hold the
    /// derivative there as convex combinations. A rational piece C = H / w about the centroid c of its projected
    /// points: w (C − c) = G with G = H − c w polynomial, so by the rule of Leibniz w C⁽ᵐ⁾ = G⁽ᵐ⁾ − Σₖ₌₁ᵐ C(m, k) w⁽ᵏ⁾
    /// (C − c)⁽ᵐ⁻ᵏ⁾, and |C⁽ᵐ⁾| ≤ (|G⁽ᵐ⁾| + Σₖ₌₁ᵐ C(m, k) |w⁽ᵏ⁾| |(C − c)⁽ᵐ⁻ᵏ⁾|) / w_min with |C − c| at most the
    /// largest distance of a projected point of the part from c, the hodographs of G and of w bounded by their
    /// coefficients cut to the part and w_min the lightest weight of the part (the weights are positive, w their convex
    /// combination). For m = 1 that is the bound of [`Segment::derivative_bound`]. Every operation on ranges rounded
    /// outward or as an [`UpperBound`], so that the bounds hold for the piece as stored. The bounds in one seminorm do
    /// not depend on the others asked with it.
    ///
    /// The bounds of the higher derivatives of a NURBS curve
    /// ([`crate::CurveEval::derivative_bounds_to_fourth`]), rational or not, and of the functions of a loft.
    ///
    /// # Preconditions
    /// t0 < t1; t0 ≤ a ≤ b ≤ t1; K ≥ 1; M ≥ 1.
    ///
    /// # Cost
    /// O(K · D · degree²) operations on ranges for the cuts, O(K · M · degree) seminorms, no allocation.
    pub(crate) fn derivative_bounds_over<const D: usize, const K: usize, const M: usize>(
        &self,
        part: (f64, f64),
        shift: P,
        norms: impl Fn(&[[Range; D]]) -> [UpperBound; M] + Copy,
    ) -> [[UpperBound; K]; M]
    where
        P: Coordinates<D>,
    {
        let n = self.degree;
        let span = (self.t0, self.t1);
        let by = ranges_of(shift);
        let mut bounds = [[UpperBound::ZERO; K]; M];
        let set = |bounds: &mut [[UpperBound; K]; M], k: usize, values: [UpperBound; M]| {
            for (b, v) in bounds.iter_mut().zip(values) {
                b[k] = v;
            }
        };
        let points = self.point_ranges();
        if !self.rational {
            derivative_coefficient_ranges::<D, K>(&points[..=n], span, part, |k, c| {
                let values = if k == 0 { norms_of_moved(c, by, norms) } else { norms(c) };
                set(&mut bounds, k, values);
            });
            return bounds;
        }
        let mut weights = [[Range::point(0.0); 1]; SEGMENT_CAPACITY];
        for (slot, &w) in weights.iter_mut().zip(&self.weights[..=n]) {
            *slot = [Range::point(w)];
        }
        let centre = self.subdivided(part.0, part.1).hull().fold(P::ZERO, |sum, p| sum + p) * (1.0 / (n + 1) as f64);
        quotient_bounds(
            &points[..=n],
            &weights[..=n],
            (span, part),
            (ranges_of(centre), by),
            norms,
        )
    }
}

/// The largest of the `coefficients`, each moved by `by`, in each of the seminorms `norms`.
fn norms_of_moved<const D: usize, const M: usize>(
    coefficients: &[[Range; D]],
    by: [Range; D],
    norms: impl Fn(&[[Range; D]]) -> [UpperBound; M],
) -> [UpperBound; M] {
    with_places::<SEGMENT_CAPACITY, _, _>(coefficients.len(), [Range::point(0.0); D], |moved| {
        for (moved, c) in moved.iter_mut().zip(coefficients) {
            *moved = std::array::from_fn(|d| c[d].plus(by[d]));
        }
        norms(moved)
    })
}

/// The bounds of [`Segment::derivative_bounds_over`] for a rational piece H / w, from the ranges of its homogeneous
/// points and of its weights.
///
/// # Parameters
/// - `points`, `weights`: the Bernstein coefficients of H and of w, each a range that holds the exact one.
/// - `span`, `part`: the range of the piece and the part of it the bounds hold over.
/// - `centre`, `by`: the point c about which the quotient is taken, any point, best one amid the piece, and the vector
///   by which the value is moved for its own bound (entry 0).
/// - `norms`: as there.
///
/// # Preconditions
/// Those of [`Segment::derivative_bounds_over`]; as many weights as points, all positive.
///
/// # Cost
/// That of [`Segment::derivative_bounds_over`].
fn quotient_bounds<const D: usize, const K: usize, const M: usize>(
    points: &[[Range; D]],
    weights: &[[Range; 1]],
    (span, part): ((f64, f64), (f64, f64)),
    (centre, by): ([Range; D], [Range; D]),
    norms: impl Fn(&[[Range; D]]) -> [UpperBound; M] + Copy,
) -> [[UpperBound; K]; M] {
    let n = points.len() - 1;
    let mut bounds = [[UpperBound::ZERO; K]; M];
    let set = |bounds: &mut [[UpperBound; K]; M], k: usize, values: [UpperBound; M]| {
        for (b, v) in bounds.iter_mut().zip(values) {
            b[k] = v;
        }
    };
    // The projected points of the part, H / w on ranges, and the least weight there.
    let mut projected = [[Range::point(0.0); D]; SEGMENT_CAPACITY];
    let mut lightest = f64::INFINITY;
    let mut cut_weights = [Range::point(1.0); SEGMENT_CAPACITY];
    derivative_coefficient_ranges::<1, 1>(weights, span, part, |_, c| {
        for (slot, w) in cut_weights.iter_mut().zip(c) {
            *slot = w[0];
            lightest = smaller_exact(
                lightest,
                w[0].lo(),
                "weights of one piece, the lightest of which bounds it; a tie changes nothing",
            );
        }
    });
    derivative_coefficient_ranges::<D, 1>(points, span, part, |_, c| {
        for ((slot, h), w) in projected.iter_mut().zip(c).zip(&cut_weights) {
            *slot = std::array::from_fn(|d| h[d].over(*w));
        }
    });
    let projected = &projected[..=n];
    set(&mut bounds, 0, norms_of_moved(projected, by, norms));
    // G = H − c w on ranges.
    let mut centred = [[Range::point(0.0); D]; SEGMENT_CAPACITY];
    for (slot, (h, w)) in centred.iter_mut().zip(points.iter().zip(weights)) {
        *slot = std::array::from_fn(|d| h[d].minus(centre[d].times(w[0])));
    }
    let lightest = LowerBound::new(lightest);
    let mut about = [[UpperBound::ZERO; K]; M];
    let negative: [Range; D] = std::array::from_fn(|d| Range::point(0.0).minus(centre[d]));
    set(&mut about, 0, norms_of_moved(projected, negative, norms));
    let mut changes = [UpperBound::ZERO; K];
    derivative_coefficient_ranges::<1, K>(weights, span, part, |k, c| {
        changes[k] = magnitude_of(c);
    });
    let mut centred_bounds = [[UpperBound::ZERO; K]; M];
    derivative_coefficient_ranges::<D, K>(&centred[..=n], span, part, |k, c| {
        set(&mut centred_bounds, k, norms(c));
    });
    for i in 0..M {
        for m in 1..K {
            let carried: UpperBound = (1..=m)
                .map(|k| UpperBound::new(binomial(m, k)) * (changes[k] * about[i][m - k]))
                .sum();
            about[i][m] = (centred_bounds[i][m] + carried).over(lightest);
            bounds[i][m] = about[i][m];
        }
    }
    bounds
}

/// The factor between the k-th derivative of a polynomial of degree n over the range and the k-th differences of its
/// Bernstein coefficients: n!/(n − k)! / widthᵏ, multiplied out factor by factor, on ranges rounded outward.
///
/// # Preconditions
/// k ≤ n; the range has a width.
fn difference_factor(n: usize, k: usize, (lo, hi): (f64, f64)) -> Range {
    let width = Range::point(hi).minus(Range::point(lo));
    ((n - k + 1)..=n).fold(Range::point(1.0), |f, m| f.times(Range::point(m as f64).over(width)))
}

/// Bounds of the mixed partial derivatives of a patch, entry [i][j] of ∂uⁱ ∂vʲ, up to the order
/// [`NEXT_DERIVATIVE_ORDER`] in each direction ([`Patch::coefficient_derivative_bounds`]).
type MixedBounds = [[UpperBound; NEXT_DERIVATIVE_ORDER + 1]; NEXT_DERIVATIVE_ORDER + 1];

/// A piece of a surface in Bernstein form over a rectangle of (u, v).
///
/// Invariant: (degree_u + 1)(degree_v + 1) ≤ [`PATCH_CAPACITY`] places are used, row by row as the control points of
/// a NURBS surface (index i · (degree_v + 1) + j, i in u); all weights are positive (1 for a patch that is not
/// rational); rational points are homogeneous. Established by its creators.
///
/// # Cost
/// 144 points and weights on the stack, about 4.6 KB.
#[derive(Clone, Copy, Debug)]
pub struct Patch {
    pub(crate) degree_u: usize,
    pub(crate) degree_v: usize,
    pub(crate) region: Box2,
    pub(crate) points: [Vec3; PATCH_CAPACITY],
    pub(crate) weights: [f64; PATCH_CAPACITY],
    pub(crate) rational: bool,
    /// Whether the patch is known to have the same weights in every row, up to the rounding of the cuts that made it:
    /// they change only along v. Its derivatives along u then have the denominator w(v) as well, which bounds them
    /// more tightly ([`Patch::higher_derivative_bounds`]). Set by a surface whose control points are weighted so, and
    /// kept by a cut; false says nothing.
    pub(crate) weights_only_across: bool,
}

/// The projected points H / w of the coefficients `points` with their `weights`; the points as they stand where there
/// are none.
fn projected<'a>(points: &'a [Vec3], weights: Option<&'a [f64]>) -> impl Iterator<Item = Vec3> + Clone + 'a {
    points.iter().enumerate().map(move |(k, &point)| match weights {
        Some(weights) => point * (1.0 / weights[k]),
        None => point,
    })
}

/// The range of p · `d` over the points `hull` of a patch, whose convex hull holds it.
fn extent_of(hull: impl Iterator<Item = Vec3>, d: Vec3) -> Range {
    Range::hull(hull.map(|x| x.dot(d))).expect("a patch has coefficients")
}

/// A [`Patch`] as it is kept: only the places its degrees use, on the heap.
///
/// Invariant: `points` holds the (degree_u + 1)(degree_v + 1) places of the patch in their order, `weights` as many or
/// none for a patch that is not rational, whose weights are all 1. Established by [`Patch::kept`].
///
/// # Cost
/// 80 bytes and, on the heap, 24 bytes per place and 8 more for a rational patch: 384 bytes for a bicubic one.
#[derive(Clone, Debug)]
pub(crate) struct KeptPatch {
    degree_u: usize,
    degree_v: usize,
    region: Box2,
    points: Box<[Vec3]>,
    weights: Option<Box<[f64]>>,
}

impl KeptPatch {
    /// The number of its control points.
    pub(crate) fn places(&self) -> usize {
        self.points.len()
    }

    /// The rectangle of (u, v) it covers.
    pub(crate) fn region(&self) -> Box2 {
        self.region
    }

    /// [`Patch::extent_along`], without the patch on the stack.
    ///
    /// # Cost
    /// One dot product per coefficient, no allocation.
    pub(crate) fn extent_along(&self, d: Vec3) -> Range {
        extent_of(projected(&self.points, self.weights.as_deref()), d)
    }

    /// The patch, on the stack again.
    ///
    /// # Cost
    /// A copy of the places and the filling of the rest of the [`PATCH_CAPACITY`] places.
    pub(crate) fn patch(&self) -> Patch {
        let mut patch = Patch::new(self.degree_u, self.degree_v, self.region, self.weights.is_some());
        patch.points[..self.points.len()].copy_from_slice(&self.points);
        if let Some(weights) = &self.weights {
            patch.weights[..weights.len()].copy_from_slice(weights);
        }
        patch
    }
}

impl Patch {
    /// The number of places its degrees use, one per control point: (degree_u + 1)(degree_v + 1).
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn places(&self) -> usize {
        (self.degree_u + 1) * (self.degree_v + 1)
    }

    /// The patch without the places its degrees leave unused, to be kept in number.
    ///
    /// # Cost
    /// One allocation, two for a rational patch.
    pub(crate) fn kept(&self) -> KeptPatch {
        let used = self.places();
        KeptPatch {
            degree_u: self.degree_u,
            degree_v: self.degree_v,
            region: self.region,
            points: self.points[..used].into(),
            weights: self.rational.then(|| self.weights[..used].into()),
        }
    }

    /// An empty patch of the given degrees over `region`, to be filled by its creator.
    ///
    /// # Preconditions
    /// (degree_u + 1)(degree_v + 1) ≤ [`PATCH_CAPACITY`].
    pub(crate) fn new(degree_u: usize, degree_v: usize, region: Box2, rational: bool) -> Patch {
        assert!(
            (degree_u + 1) * (degree_v + 1) <= PATCH_CAPACITY,
            "a patch of degree ({degree_u}, {degree_v}) does not fit {PATCH_CAPACITY} places"
        );
        Patch {
            degree_u,
            degree_v,
            region,
            points: [Vec3::ZERO; PATCH_CAPACITY],
            weights: [1.0; PATCH_CAPACITY],
            rational,
            weights_only_across: false,
        }
    }

    /// The index of the coefficient (i, j).
    pub(crate) fn index(&self, i: usize, j: usize) -> usize {
        i * (self.degree_v + 1) + j
    }

    /// The degrees in u and in v.
    pub fn degrees(&self) -> (usize, usize) {
        (self.degree_u, self.degree_v)
    }

    /// The rectangle of (u, v) the patch spans.
    pub fn region(&self) -> Box2 {
        self.region
    }

    /// True if the patch has weights other than 1.
    pub fn is_rational(&self) -> bool {
        self.rational
    }

    /// The coefficient (i, j), i in u: the control point, projected (H / w) if rational.
    ///
    /// # Preconditions
    /// i ≤ degree in u, j ≤ degree in v.
    pub fn point(&self, i: usize, j: usize) -> Vec3 {
        assert!(
            i <= self.degree_u && j <= self.degree_v,
            "a patch of degree ({}, {}) has no coefficient ({i}, {j})",
            self.degree_u,
            self.degree_v
        );
        let k = self.index(i, j);
        if self.rational {
            self.points[k] * (1.0 / self.weights[k])
        } else {
            self.points[k]
        }
    }

    /// The weight of the coefficient (i, j); 1 if not rational.
    ///
    /// # Preconditions
    /// i ≤ degree in u, j ≤ degree in v.
    pub fn weight(&self, i: usize, j: usize) -> f64 {
        assert!(
            i <= self.degree_u && j <= self.degree_v,
            "a patch of degree ({}, {}) has no coefficient ({i}, {j})",
            self.degree_u,
            self.degree_v
        );
        self.weights[self.index(i, j)]
    }

    /// The point at (u, v), the first of [`Patch::derivatives_at`] bit for bit, without the derivatives: de Casteljau on
    /// the coefficients, and on the weights of a rational patch only, first along v per row, then along u. Also beyond
    /// the region, where the polynomial continues.
    ///
    /// # Preconditions
    /// The region has a width in both directions.
    ///
    /// # Cost
    /// O((degree_u + 1) · degree_v² + degree_u²), no allocation.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // The bilinear surface (u, v, u · v) over [0, 1]² is its own patch.
    /// let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
    /// let corner = |u: f64, v: f64| Vec3::new(u, v, u * v);
    /// let points = vec![corner(0.0, 0.0), corner(0.0, 1.0), corner(1.0, 0.0), corner(1.0, 1.0)];
    /// let surface = NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a surface");
    /// let square = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// let patch = Surface::Nurbs(Arc::new(surface)).approximate(square).expect("a patch").patch;
    /// assert!(patch.value(0.5, 0.25).dist(Vec3::new(0.5, 0.25, 0.125)) < 1e-12);
    /// ```
    pub fn value(&self, u: f64, v: f64) -> Vec3 {
        let r = self.region;
        let (x, y) = ((u - r.min.x) / (r.max.x - r.min.x), (v - r.min.y) / (r.max.y - r.min.y));
        let (p, q) = (self.degree_u, self.degree_v);
        let row = |i: usize| self.index(i, 0)..=self.index(i, q);
        let point = with_places::<PATCH_POINTS, _, _>(p + 1, Vec3::ZERO, |h| {
            for (i, at) in h.iter_mut().enumerate() {
                *at = bernstein_value_and_slope(&self.points[row(i)], y).0;
            }
            bernstein_value_and_slope(h, x).0
        });
        if !self.rational {
            return point;
        }
        let weight = with_places::<PATCH_POINTS, _, _>(p + 1, 0.0, |w| {
            for (i, at) in w.iter_mut().enumerate() {
                *at = bernstein_value_and_slope(&self.weights[row(i)], y).0;
            }
            bernstein_value_and_slope(w, x).0
        });
        point * (1.0 / weight)
    }

    /// The point at (u, v) with its first derivatives (S, S_u, S_v), by de Casteljau on the homogeneous coefficients
    /// and the weights, first along v per row, then along u, and the rule of the quotient for a rational patch. Also
    /// beyond the region, where the polynomial continues.
    ///
    /// # Preconditions
    /// The region has a width in both directions.
    ///
    /// # Cost
    /// O((degree_u + 1) · (degree_v + 1) · (degree_u + degree_v)), no allocation.
    pub fn derivatives_at(&self, u: f64, v: f64) -> (Vec3, Vec3, Vec3) {
        let r = self.region;
        let (wu, wv) = (r.max.x - r.min.x, r.max.y - r.min.y);
        let (x, y) = ((u - r.min.x) / wu, (v - r.min.y) / wv);
        let (p, q) = (self.degree_u, self.degree_v);
        let mut h = [Vec3::ZERO; PATCH_POINTS];
        let mut hv = [Vec3::ZERO; PATCH_POINTS];
        let mut w = [0.0; PATCH_POINTS];
        let mut w_v = [0.0; PATCH_POINTS];
        for i in 0..=p {
            let row = &self.points[self.index(i, 0)..=self.index(i, q)];
            let weights = &self.weights[self.index(i, 0)..=self.index(i, q)];
            (h[i], hv[i]) = bernstein_value_and_slope(row, y);
            (w[i], w_v[i]) = bernstein_value_and_slope(weights, y);
        }
        let (point, along_u) = bernstein_value_and_slope(&h[..=p], x);
        let (along_v, _) = bernstein_value_and_slope(&hv[..=p], x);
        let (h_u, h_v) = (along_u * (1.0 / wu), along_v * (1.0 / wv));
        if !self.rational {
            return (point, h_u, h_v);
        }
        let (weight, weight_u) = bernstein_value_and_slope(&w[..=p], x);
        let (weight_v, _) = bernstein_value_and_slope(&w_v[..=p], x);
        let s = point * (1.0 / weight);
        (
            s,
            (h_u - s * (weight_u / wu)) * (1.0 / weight),
            (h_v - s * (weight_v / wv)) * (1.0 / weight),
        )
    }

    /// The partial derivatives of the fourth order at (u, v), place i holding ∂uⁱ ∂v⁴⁻ⁱ S: one order above what
    /// [`Patch::derivatives_at`] and the evaluation of a surface give. Every derivative ∂uᵏ ∂vˡ with k + l ≤ 4 of the
    /// homogeneous coefficients, and of the weights of a rational patch, is the Bernstein polynomial of their k-th
    /// forward differences along u and l-th along v, times p!/(p − k)! · q!/(q − l)! / (Δuᵏ Δvˡ); a rational patch
    /// then takes the rule of the quotient in the order of growing k and l: S^(k,l) = (A^(k,l) − Σ binom(k, i) ·
    /// binom(l, j) · w^(i,j) · S^(k−i,l−j)) / w, the sum over i ≤ k, j ≤ l without i = j = 0. Also beyond the region,
    /// where the polynomial continues.
    ///
    /// # Preconditions
    /// The region has a width in both directions.
    ///
    /// # Cost
    /// Fifteen derivatives of the coefficients (thirty for a rational patch), each O((degree_u + 1) · (degree_v + 1) ·
    /// (degree_u + degree_v)); a buffer of the coefficients on the stack, no allocation.
    pub fn fourth_derivatives_at(&self, u: f64, v: f64) -> [Vec3; FOURTH_DERIVATIVES] {
        const ORDERS: usize = NEXT_DERIVATIVE_ORDER + 1;
        let r = self.region;
        let widths = (r.max.x - r.min.x, r.max.y - r.min.y);
        let place = ((u - r.min.x) / widths.0, (v - r.min.y) / widths.1);
        let mut a = [[Vec3::ZERO; ORDERS]; ORDERS];
        let mut w = [[0.0; ORDERS]; ORDERS];
        for k in 0..=NEXT_DERIVATIVE_ORDER {
            for l in 0..=NEXT_DERIVATIVE_ORDER - k {
                a[k][l] = self.coefficient_derivative_at(k, l, place, widths, |n| self.points[n]);
                if self.rational {
                    w[k][l] = self.coefficient_derivative_at(k, l, place, widths, |n| self.weights[n]);
                }
            }
        }
        if !self.rational {
            return std::array::from_fn(|i| a[i][NEXT_DERIVATIVE_ORDER - i]);
        }
        let mut s = [[Vec3::ZERO; ORDERS]; ORDERS];
        for k in 0..=NEXT_DERIVATIVE_ORDER {
            for l in 0..=NEXT_DERIVATIVE_ORDER - k {
                let mut x = a[k][l];
                for i in 0..=k {
                    for j in 0..=l {
                        if i + j > 0 {
                            x = x - s[k - i][l - j] * (binomial(k, i) * binomial(l, j) * w[i][j]);
                        }
                    }
                }
                s[k][l] = x * (1.0 / w[0][0]);
            }
        }
        std::array::from_fn(|i| s[i][NEXT_DERIVATIVE_ORDER - i])
    }

    /// ∂uᵏ ∂vˡ at the place (x, y) of [0, 1]² of the Bernstein polynomial whose coefficients `of` gives by their place
    /// in the patch (the homogeneous points or the weights): the polynomial of the k-th forward differences along u
    /// and the l-th along v, of the degrees (p − k, q − l), times p!/(p − k)! · q!/(q − l)! over the widths of the
    /// region to the powers k and l. Zero where k or l exceeds the degree.
    ///
    /// # Cost
    /// O((degree_u + 1) · (degree_v + 1) · (k + l + degree_u + degree_v)), no allocation.
    fn coefficient_derivative_at<P: VectorSpace>(
        &self,
        k: usize,
        l: usize,
        (x, y): (f64, f64),
        (wu, wv): (f64, f64),
        of: impl Fn(usize) -> P,
    ) -> P {
        let (p, q) = (self.degree_u, self.degree_v);
        if k > p || l > q {
            return P::ZERO;
        }
        let across = q + 1;
        let mut grid = [P::ZERO; PATCH_CAPACITY];
        for i in 0..=p {
            for j in 0..=q {
                grid[i * across + j] = of(self.index(i, j));
            }
        }
        for step in 0..l {
            for i in 0..=p {
                for j in 0..q - step {
                    grid[i * across + j] = grid[i * across + j + 1] - grid[i * across + j];
                }
            }
        }
        for step in 0..k {
            for i in 0..p - step {
                for j in 0..=q - l {
                    grid[i * across + j] = grid[(i + 1) * across + j] - grid[i * across + j];
                }
            }
        }
        let mut rows = [P::ZERO; BERNSTEIN_CAPACITY];
        for (i, row) in rows.iter_mut().enumerate().take(p - k + 1) {
            *row = bernstein_value_and_slope(&grid[i * across..=i * across + q - l], y).0;
        }
        let value = bernstein_value_and_slope(&rows[..=p - k], x).0;
        // p!/(p − k)! and q!/(q − l)!, and the widths to the powers k and l.
        let mut factor = 1.0;
        for step in 0..k {
            factor *= (p - step) as f64 / wu;
        }
        for step in 0..l {
            factor *= (q - step) as f64 / wv;
        }
        value * factor
    }

    /// Bounds of |∂uⁱ ∂v^(order − i) S| over the patch, not rational, at place i for i ≤ `order` (the places above
    /// it 0): [`Patch::coefficient_derivative_bounds`] of the control points. The largest length of the coefficients
    /// of each derivative, p!/(p − i)! · q!/(q − j)! / (Δuⁱ Δvʲ) times the mixed forward differences Δⁱ,ʲ of the
    /// control points, in whose convex hull the derivative lies; 0 where i or j exceeds the degree. Rounded up, so that
    /// they bound the derivatives of the patch of the control points as stored.
    ///
    /// # Preconditions
    /// The patch is not rational; `order` ≤ [`NEXT_DERIVATIVE_ORDER`]; its region has a width in every direction in
    /// which a derivative is taken.
    ///
    /// # Cost
    /// That of [`Patch::coefficient_derivative_bounds`] for one order.
    pub fn mixed_derivative_bounds(&self, order: usize) -> [f64; NEXT_DERIVATIVE_ORDER + 1] {
        assert!(
            !self.rational,
            "the derivatives in Bernstein form are those of a patch that is not rational"
        );
        let bounds = self.coefficient_derivative_bounds(order..=order, |k| Range::coordinates_of(self.points[k]));
        std::array::from_fn(|i| if i <= order { bounds[i][order - i].value() } else { 0.0 })
    }

    /// Bounds of |∂uⁱ ∂vʲ| over the region of this patch of the polynomial patch of its degrees with the coefficients
    /// `coefficient(k)` of D coordinates (place k as in the patch, each given by the ranges of its coordinates, which
    /// hold the exact one): the points (D = 3), or the weights alone (D = 1). Entry [i][j] for every i + j in `orders`;
    /// the others, and those where i or j exceeds the degree, 0.
    ///
    /// The derivative of the order (i, j) is the polynomial of the degree (p − i, q − j) whose Bernstein coefficients
    /// are the mixed forward differences Δⁱ,ʲ of the coefficients times p!/(p − i)! · q!/(q − j)! / (Δuⁱ Δvʲ), so its
    /// length is at most the largest length of those. The differences are taken as a table: Δv applied j times along
    /// every row, then Δu i times along every column, each difference of two ranges rounded outward ([`Range::minus`]),
    /// which holds the difference of every pair of numbers of its operands. By induction over the steps every entry
    /// holds the exact difference of the exact coefficients, so the bound is that of the exact patch. The factor is
    /// taken on ranges rounded outward, the lengths and the product as [`UpperBound`]s.
    ///
    /// # Preconditions
    /// The end of `orders` is at most [`NEXT_DERIVATIVE_ORDER`]; the region has a width in every direction in which a
    /// derivative of an order in `orders` is taken.
    ///
    /// # Cost
    /// About (degree_u + 1) · (degree_v + 1) differences of D ranges per step of the table, the steps of the highest
    /// order in v and those in u for each order in v; a length per coefficient of each order asked. No allocation.
    fn coefficient_derivative_bounds<const D: usize>(
        &self,
        orders: std::ops::RangeInclusive<usize>,
        coefficient: impl Fn(usize) -> [Range; D],
    ) -> MixedBounds {
        let count = self.places();
        with_places::<{ 2 * PATCH_CAPACITY }, _, _>(2 * count, [Range::point(0.0); D], |places| {
            let (rows, table) = places.split_at_mut(count);
            self.bounds_of_differences(orders, coefficient, rows, table)
        })
    }

    /// [`Patch::coefficient_derivative_bounds`] in the places for its two tables, one per coefficient in each: `rows` for
    /// the differences along v, `table` for those along u of them.
    fn bounds_of_differences<const D: usize>(
        &self,
        orders: std::ops::RangeInclusive<usize>,
        coefficient: impl Fn(usize) -> [Range; D],
        rows: &mut [[Range; D]],
        table: &mut [[Range; D]],
    ) -> MixedBounds {
        let (lowest, highest) = (*orders.start(), *orders.end());
        assert!(
            highest <= NEXT_DERIVATIVE_ORDER,
            "mixed derivatives are bounded up to the order {NEXT_DERIVATIVE_ORDER}, asked {highest}"
        );
        let (p, q) = (self.degree_u, self.degree_v);
        let r = self.region;
        // The orders of the derivatives in each direction, 0 to the fourth; the bound of (i, j) at i · ORDERS + j.
        const ORDERS: usize = NEXT_DERIVATIVE_ORDER + 1;
        let mut bounds = [UpperBound::ZERO; ORDERS * ORDERS];
        // Coefficient (i, l) at place i · across + l, as in the patch; Δvʲ of the coefficients in `rows`, l ≤ q − j.
        let across = q + 1;
        let difference = |a: [Range; D], b: [Range; D]| -> [Range; D] { std::array::from_fn(|c| a[c].minus(b[c])) };
        for (k, slot) in rows.iter_mut().enumerate() {
            *slot = coefficient(k);
        }
        for j in 0..=q.min(highest) {
            if j > 0 {
                for i in 0..=p {
                    for l in 0..=q - j {
                        let k = i * across + l;
                        rows[k] = difference(rows[k + 1], rows[k]);
                    }
                }
            }
            // The orders in u with i + j in `orders`; none where even the highest in u stays below them.
            let most = p.min(highest - j);
            if most + j < lowest {
                continue;
            }
            // Δuⁱ Δvʲ for i ≥ 1 in `table`, p − i + 1 rows of q − j + 1; for i = 0 it is `rows` itself.
            for i in 0..=most {
                if i > 0 {
                    for row in 0..=p - i {
                        for l in 0..=q - j {
                            let k = row * across + l;
                            table[k] = if i == 1 {
                                difference(rows[k + across], rows[k])
                            } else {
                                difference(table[k + across], table[k])
                            };
                        }
                    }
                }
                if i + j < lowest {
                    continue;
                }
                let current: &[_] = if i == 0 { rows } else { table };
                let largest = UpperBound::longest_over(
                    current
                        .chunks_exact(across)
                        .take(p - i + 1)
                        .flat_map(|row| row[..=q - j].iter().copied()),
                );
                let scale = difference_factor(p, i, (r.min.x, r.max.x))
                    .times(difference_factor(q, j, (r.min.y, r.max.y)))
                    .largest_magnitude();
                bounds[i * ORDERS + j] = largest * UpperBound::new(scale);
            }
        }
        std::array::from_fn(|i| std::array::from_fn(|j| bounds[i * ORDERS + j]))
    }

    /// Bounds of the partial derivatives of the third order over the patch, and of the fourth where `fourth` asks them
    /// (∞, no statement, where not): `third[i]` bounds |∂uⁱ ∂v³⁻ⁱ S|, `fourth[i]` bounds |∂uⁱ ∂v⁴⁻ⁱ S|. The third are
    /// the same either way. Not rational: [`Patch::coefficient_derivative_bounds`] of the control points. Rational, S =
    /// H / w with positive weights: by the rule of Leibniz in two variables about the centroid c of the projected
    /// points, the extension of that of a rational piece of a curve ([`Segment::derivative_bounds_over`]): w (S − c) = G
    /// with G = H − c w polynomial, so for every multi-index α ≠ 0
    ///
    /// ∂^α S = (∂^α G − Σ_{0 ≠ β ≤ α} C(α, β) ∂^β w · ∂^{α−β} (S − c)) / w,
    ///
    /// with C(α, β) the product of the binomials per direction, and |∂^α (S − c)| ≤ A_α by induction over |α|: A_0 the
    /// largest distance of a projected point from c (S is their convex combination, the weights being positive), and
    /// A_α = (|∂^α G| + Σ C(α, β) |∂^β w| A_{α−β}) / w_min, the derivatives of the polynomials G and w bounded by their
    /// coefficients ([`Patch::coefficient_derivative_bounds`]) and w_min the lightest weight. Every quantity on ranges
    /// rounded outward or as an [`UpperBound`]. Rational with weights that change only along v: row by row
    /// ([`Patch::bounds_by_rows`]).
    ///
    /// # Preconditions
    /// The region has a width in both directions.
    ///
    /// # Cost
    /// Not rational: one table of the differences of the points up to the third order, or the fourth. Rational: one of
    /// G and one of w (of one coordinate) from the first order up, G computed once per coefficient and kept on the
    /// stack, and the induction over the multi-indices; no allocation.
    pub(crate) fn higher_derivative_bounds(&self, fourth: bool) -> HigherDerivativeBounds {
        let none = [UpperBound::INFINITY; FOURTH_DERIVATIVES];
        let highest = if fourth {
            NEXT_DERIVATIVE_ORDER
        } else {
            MAX_DERIVATIVE_ORDER
        };
        let taken = |bounds: &MixedBounds| HigherDerivativeBounds {
            third: std::array::from_fn(|i| bounds[i][MAX_DERIVATIVE_ORDER - i]),
            fourth: if fourth {
                std::array::from_fn(|i| bounds[i][NEXT_DERIVATIVE_ORDER - i])
            } else {
                none
            },
        };
        if !self.rational {
            let bounds = self.coefficient_derivative_bounds(MAX_DERIVATIVE_ORDER..=highest, |k| {
                Range::coordinates_of(self.points[k])
            });
            return taken(&bounds);
        }
        if self.weights_only_across {
            return taken(&self.bounds_by_rows(highest));
        }
        let count = self.places();
        let projected = |k: usize| Range::coordinates_of(self.points[k]).map(|h| h.over(Range::point(self.weights[k])));
        let centre = self.hull().fold(Vec3::ZERO, |sum, p| sum + p) * (1.0 / count as f64);
        let centre = Range::coordinates_of(centre);
        // G = H − c w, the coefficients on ranges, each computed once: the table of its differences reads them.
        let mut centred = [[Range::point(0.0); 3]; PATCH_CAPACITY];
        for (k, slot) in centred.iter_mut().enumerate().take(count) {
            let (h, w) = (Range::coordinates_of(self.points[k]), Range::point(self.weights[k]));
            *slot = std::array::from_fn(|d| h[d].minus(centre[d].times(w)));
        }
        let of_centred = self.coefficient_derivative_bounds(1..=highest, |k| centred[k]);
        // The induction below reads every bound of w for each multi-index above it.
        let of_weights = self.coefficient_derivative_bounds(1..=highest, |k| [Range::point(self.weights[k])]);
        let lightest = LowerBound::new(smallest_exact(
            self.weights[..count].iter().copied(),
            f64::INFINITY,
            "weights of one patch, the lightest of which bounds it; a tie changes nothing",
        ));
        // A_α at [a][b] for α = (a, b), a in u, b in v.
        let mut about: MixedBounds = [[UpperBound::ZERO; NEXT_DERIVATIVE_ORDER + 1]; NEXT_DERIVATIVE_ORDER + 1];
        about[0][0] = (0..count).fold(UpperBound::ZERO, |largest, k| {
            let p = projected(k);
            largest.larger(UpperBound::length_over::<3>(std::array::from_fn(|d| {
                p[d].minus(centre[d])
            })))
        });
        for order in 1..=highest {
            for a in 0..=order {
                let b = order - a;
                let mut sum = of_centred[a][b];
                for c in 0..=a {
                    for d in 0..=b {
                        if c + d == 0 {
                            continue;
                        }
                        let binomials = UpperBound::new(binomial(a, c) * binomial(b, d));
                        sum = sum + binomials * (of_weights[c][d] * about[a - c][b - d]);
                    }
                }
                about[a][b] = sum.over(lightest);
            }
        }
        taken(&about)
    }

    /// Bounds of |∂uᵃ ∂vᵇ S| over the patch for a + b ≤ `highest`, the others 0, of a rational patch whose weights
    /// change only along v.
    ///
    /// The denominator w(v) does not depend on u. So S = Σᵢ Bᵢ(u) Hᵢ(v) / w(v) with the row Hᵢ of the homogeneous
    /// points, and ∂uᵃ S is the same sum of the rows of the a-th differences along u, times p!/(p − a)! / Δuᵃ: a convex
    /// combination of rational curves in v, each bounded about its own centroid ([`quotient_bounds`]). A derivative
    /// across the patch so depends on the width of its rows and not on their distance from one another, by which a
    /// bound about one centre of the whole patch grows with the length of the patch along u.
    ///
    /// # Preconditions
    /// The patch is rational and has [`Patch::weights_only_across`]; `highest` ≤ [`NEXT_DERIVATIVE_ORDER`]. The region
    /// has a width in both directions.
    ///
    /// # Cost
    /// [`quotient_bounds`] for each row of the differences of the orders 0 to `highest`, at most 5 (p + 1); no
    /// allocation.
    fn bounds_by_rows(&self, highest: usize) -> MixedBounds {
        const ORDERS: usize = NEXT_DERIVATIVE_ORDER + 1;
        assert!(
            self.rational && self.weights_only_across,
            "the weights of the patch change only along v"
        );
        let (p, across) = (self.degree_u, self.degree_v + 1);
        let r = self.region;
        let (along_u, along_v) = ((r.min.x, r.max.x), (r.min.y, r.max.y));
        let mut weights = [[Range::point(1.0); 1]; SEGMENT_CAPACITY];
        for (slot, &w) in weights.iter_mut().zip(&self.weights[..across]) {
            *slot = [Range::point(w)];
        }
        let weights = &weights[..across];
        let still = [Range::point(0.0); 3];
        let mut rows = [still; PATCH_CAPACITY];
        for (slot, &h) in rows.iter_mut().zip(&self.points[..self.places()]) {
            *slot = Range::coordinates_of(h);
        }
        let mut bounds: MixedBounds = [[UpperBound::ZERO; ORDERS]; ORDERS];
        for (a, bounds) in bounds.iter_mut().enumerate().take(p.min(highest) + 1) {
            if a > 0 {
                for k in 0..(p - a + 1) * across {
                    rows[k] = std::array::from_fn(|d| rows[k + across][d].minus(rows[k][d]));
                }
            }
            let scale = UpperBound::new(difference_factor(p, a, along_u).largest_magnitude());
            for row in rows.chunks_exact(across).take(p - a + 1) {
                let sum = row.iter().zip(weights).fold([0.0; 3], |sum, (h, w)| {
                    std::array::from_fn(|d| sum[d] + h[d].middle() / w[0].middle())
                });
                let centre = sum.map(|x| Range::point(x / across as f64));
                let [of_row] =
                    quotient_bounds::<3, ORDERS, 1>(row, weights, (along_v, along_v), (centre, still), |vectors| {
                        [length_of(vectors)]
                    });
                for (bound, of_row) in bounds.iter_mut().zip(of_row).take(highest - a + 1) {
                    *bound = bound.larger(of_row * scale);
                }
            }
        }
        bounds
    }

    /// The column j (all i) as a segment in u.
    fn column(&self, j: usize) -> Segment<Vec3> {
        let mut s = Segment::empty(self.degree_u, self.region.min.x, self.region.max.x, self.rational);
        for i in 0..=self.degree_u {
            s.points[i] = self.points[self.index(i, j)];
            s.weights[i] = self.weights[self.index(i, j)];
        }
        s
    }

    /// The row i (all j) as a segment in v.
    fn row(&self, i: usize) -> Segment<Vec3> {
        let mut s = Segment::empty(self.degree_v, self.region.min.y, self.region.max.y, self.rational);
        for j in 0..=self.degree_v {
            s.points[j] = self.points[self.index(i, j)];
            s.weights[j] = self.weights[self.index(i, j)];
        }
        s
    }

    /// The boundary curve of the patch at `side`, with the parameter of the patch along it: at UMin and UMax the
    /// first and the last row (a segment in v), at VMin and VMax the first and the last column (a segment in u). Exact:
    /// the patch interpolates its boundary rows of coefficients, which are the Bernstein form of its sides.
    ///
    /// # Cost
    /// O(degree), no allocation.
    pub fn boundary(&self, side: SurfaceSide) -> Segment<Vec3> {
        match side {
            SurfaceSide::UMin => self.row(0),
            SurfaceSide::UMax => self.row(self.degree_u),
            SurfaceSide::VMin => self.column(0),
            SurfaceSide::VMax => self.column(self.degree_v),
        }
    }

    /// The range of d·p over the control points p. Their convex hull contains the patch, so this bounds
    /// the projection of the patch up to the rounding of the dot products.
    ///
    /// # Parameters
    /// - `d`: the direction of projection, of any length.
    ///
    /// # Returns
    /// The smallest interval containing the computed dot products, including for rational control points.
    ///
    /// # Preconditions
    /// `d` is finite. A separating axis test must include a margin for the rounding of the projections.
    ///
    /// # Cost
    /// One dot product per coefficient, no allocation.
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// # use pm_geometry::{KnotVector, NurbsSurface, Surface};
    /// # use pm_numerics::{Box2, Range, Vec2, Vec3};
    /// # let k = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).unwrap());
    /// # let points = vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::X + Vec3::Y];
    /// # let surface = Surface::Nurbs(Arc::new(NurbsSurface::new(k.clone(), k, points, vec![]).unwrap()));
    /// # let square = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// // The diagonal projection of the unit square is the interval from 0 to 2.
    /// let patch = surface.approximate(square).unwrap().patch;
    /// assert_eq!(patch.extent_along(Vec3::X + Vec3::Y), Range::new(0.0, 2.0));
    /// ```
    pub fn extent_along(&self, d: Vec3) -> Range {
        extent_of(self.hull(), d)
    }

    /// The oriented box of the patch after Li et al. (2026): its axes the frame of the four corners
    /// ([`OrientedBox::quad_axes`], the corners of a patch are its corner coefficients), the axes of space where the
    /// corners give none (a patch collapsed along u), and along each axis the range of the projected coefficients, in
    /// whose convex hull the patch lies. The box of the patch itself; whoever knows it only within a deviation widens
    /// the ranges by it (a ball about every point projects onto every axis as the same width).
    ///
    /// # Cost
    /// O((degree_u + 1) · (degree_v + 1)), no allocation.
    pub fn oriented_box(&self) -> OrientedBox {
        let (p, q) = (self.degree_u, self.degree_v);
        let corners = [self.point(0, 0), self.point(p, 0), self.point(0, q), self.point(p, q)];
        let axes = OrientedBox::quad_axes(corners).unwrap_or([Vec3::X, Vec3::Y, Vec3::Z]);
        let ranges = axes.map(|d| self.extent_along(d));
        OrientedBox::new(axes, ranges)
    }

    /// The same piece over `part` ⊆ `region`, with de Casteljau first in u, then in v.
    ///
    /// # Cost
    /// Per column and row two steps of de Casteljau, O(degree³) for the patch; one copy of the patch.
    pub fn subdivided(&self, part: Box2) -> Patch {
        let mut out = *self;
        self.cut_into(part, &mut out);
        out
    }

    /// [`Patch::subdivided`] into `out`, whose places beyond those of this patch are left as they are: only the places
    /// in use are written, so that a search that cuts many patches reuses its buffers without copying their capacity.
    ///
    /// # Cost
    /// As [`Patch::subdivided`], without the copy of the patch.
    pub fn cut_into(&self, part: Box2, out: &mut Patch) {
        out.degree_u = self.degree_u;
        out.degree_v = self.degree_v;
        out.rational = self.rational;
        out.weights_only_across = self.weights_only_across;
        let across = self.degree_v + 1;
        let count = (self.degree_u + 1) * across;
        let (points, weights) = (&mut out.points[..count], &mut out.weights[..count]);
        points.copy_from_slice(&self.points[..count]);
        weights.copy_from_slice(&self.weights[..count]);
        let weights = if self.rational { weights } else { &mut [] };
        // In u all columns at once, then in v row by row: the coefficients of a row lie side by side.
        cut_coefficients(
            points,
            weights,
            across,
            (self.region.min.x, self.region.max.x),
            (part.min.x, part.max.x),
        );
        let along_v = (self.region.min.y, self.region.max.y);
        for (i, row) in points.chunks_exact_mut(across).enumerate() {
            let weights = if self.rational {
                &mut weights[i * across..(i + 1) * across]
            } else {
                &mut []
            };
            cut_coefficients(row, weights, 1, along_v, (part.min.y, part.max.y));
        }
        out.region = part;
    }

    /// The projected points H / w: the piece lies in their convex hull.
    pub fn hull(&self) -> impl Iterator<Item = Vec3> + Clone + '_ {
        let used = self.places();
        projected(&self.points[..used], self.rational.then_some(&self.weights[..used]))
    }

    /// The Bernstein coefficients of the first derivative of a patch that is not rational along u (`along_u`) or v:
    /// degree / width times the differences of neighbouring coefficients along the direction, row by row. The
    /// derivative lies in their convex hull over the whole region.
    ///
    /// # Preconditions
    /// The patch is not rational and has a width in the direction.
    ///
    /// # Cost
    /// O(1) per coefficient, no allocation.
    pub fn partial_coefficients(&self, along_u: bool) -> impl Iterator<Item = Vec3> + Clone + '_ {
        let (degree, lo, hi, pairs) = self.partial_pairs(along_u);
        let scale = degree as f64 / (hi - lo);
        pairs.map(move |(a, b)| (b - a) * scale)
    }

    /// The coordinate ranges of the partial derivative in u (`along_u`) or v.
    /// Encloses the convex hull of [the derivative coefficients](Self::partial_coefficients)
    /// of the stored polynomial, rounding each operation outwards. A rational patch S = H / w has
    /// the derivative ((H − c w)′ − (S − c) w′) / w for every point c; with c in the middle of its
    /// points each factor is enclosed on its own.
    ///
    /// # Parameters
    /// - `along_u` selects the u derivative when true and the v derivative otherwise.
    ///
    /// # Returns
    /// Enclosures of the x, y and z components over the whole patch.
    ///
    /// # Preconditions
    /// The patch has a positive width in the chosen direction.
    ///
    /// # Cost
    /// One pass over adjacent pairs of controls, without allocation; for a rational patch
    /// two more over its controls.
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// # use pm_geometry::{KnotVector, NurbsSurface};
    /// # use pm_numerics::{Box2, Vec2, Vec3};
    /// # let k = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("clamped"));
    /// let points = vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(1.0, 1.0, 1.0)];
    /// let surface = NurbsSurface::new(k.clone(), k, points, Vec::new()).expect("bilinear");
    /// let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// let patch = surface.exact_patch(region).expect("one span in each direction");
    /// let [x, _, z] = patch.partial_ranges(true);
    /// // For (u, v, uv) the derivative in u is (1, 0, v).
    /// assert!(x.lo() > 0.0 && x.lo() <= 1.0 && x.hi() >= 1.0);
    /// assert!(z.lo() <= 0.0 && z.hi() >= 1.0);
    /// ```
    pub fn partial_ranges(&self, along_u: bool) -> [Range; 3] {
        if self.rational {
            return self.rational_partial_ranges(along_u);
        }
        let (degree, lo, hi, pairs) = self.partial_pairs(along_u);
        let scale = Range::point(degree as f64).over(Range::point(hi).minus(Range::point(lo)));
        pairs
            .map(|(a, b)| {
                let (a, b) = (Range::coordinates_of(a), Range::coordinates_of(b));
                std::array::from_fn(|i| b[i].minus(a[i]))
            })
            .reduce(|a, b| std::array::from_fn(|i| a[i].union(b[i])))
            .unwrap_or([Range::point(0.0); 3])
            .map(|d| d.times(scale))
    }

    /// [`Self::partial_ranges`] of a rational patch.
    fn rational_partial_ranges(&self, along_u: bool) -> [Range; 3] {
        let count = (self.degree_u + 1) * (self.degree_v + 1);
        let centre = self.hull().fold(Vec3::ZERO, |sum, p| sum + p) * (1.0 / count as f64);
        let weight = |k: usize| Range::point(self.weights[k]);
        let shifted = |k: usize| -> [Range; 3] {
            let (point, c) = (Range::coordinates_of(self.points[k]), Range::coordinates_of(centre));
            std::array::from_fn(|i| point[i].minus(c[i].times(weight(k))))
        };
        let union = |a: [Range; 3], b: [Range; 3]| std::array::from_fn(|i| a[i].union(b[i]));
        let offset = (0..count)
            .map(|k| shifted(k).map(|h| h.over(weight(k))))
            .reduce(union)
            .expect("a patch has controls");
        let weights = (0..count)
            .map(weight)
            .reduce(Range::union)
            .expect("a patch has controls");
        let (degree, lo, hi, places) = self.partial_places(along_u);
        let scale = Range::point(degree as f64).over(Range::point(hi).minus(Range::point(lo)));
        let slopes = places
            .map(|(a, b)| {
                let (from, to) = (shifted(a), shifted(b));
                let slope: [Range; 3] = std::array::from_fn(|i| to[i].minus(from[i]));
                (slope, weight(b).minus(weight(a)))
            })
            .reduce(|(a, s), (b, t)| (union(a, b), s.union(t)));
        let Some((slope, change)) = slopes else {
            return [Range::point(0.0); 3];
        };
        std::array::from_fn(|i| slope[i].minus(offset[i].times(change)).times(scale).over(weights))
    }

    /// Degree, interval and consecutive controls in the direction of the derivative.
    fn partial_pairs(&self, along_u: bool) -> (usize, f64, f64, impl Iterator<Item = (Vec3, Vec3)> + Clone + '_) {
        assert!(
            !self.rational,
            "the partial coefficients are those of a patch that is not rational"
        );
        let (degree, lo, hi, places) = self.partial_places(along_u);
        let pairs = places.map(|(a, b)| (self.points[a], self.points[b]));
        (degree, lo, hi, pairs)
    }

    /// Degree, interval and the places of consecutive controls in the direction of the derivative.
    fn partial_places(&self, along_u: bool) -> (usize, f64, f64, impl Iterator<Item = (usize, usize)> + Clone + '_) {
        let (p, q) = (self.degree_u, self.degree_v);
        let r = self.region;
        let (degree, lo, hi, rows, columns) = if along_u {
            (p, r.min.x, r.max.x, p, q + 1)
        } else {
            (q, r.min.y, r.max.y, p + 1, q)
        };
        let pairs = (0..rows).flat_map(move |i| {
            (0..columns).map(move |j| {
                let next = if along_u { (i + 1, j) } else { (i, j + 1) };
                (self.index(i, j), self.index(next.0, next.1))
            })
        });
        (degree, lo, hi, pairs)
    }

    /// Bounds of |S_u| and |S_v| over the patch: [`speed_bound`] per direction about the centroid of the projected
    /// points, with the differences of neighbouring coefficients along the direction over all rows (or columns). The
    /// proof of [`speed_bound`] holds for every fixed value of the other parameter, in which the patch is one more
    /// convex combination of its coefficients. Conservative like [`Segment::derivative_bound`]; ∞ in a direction in
    /// which the region of the patch has no width.
    ///
    /// # Cost
    /// O((degree_u + 1) · (degree_v + 1)), no allocation.
    pub fn derivative_bounds(&self) -> Vec2 {
        let (a, b) = (self.degree_u, self.degree_v);
        let count = (a + 1) * (b + 1);
        let centre = self.hull().fold(Vec3::ZERO, |sum, p| sum + p) * (1.0 / count as f64);
        let radius = largest_exact(
            self.hull().map(|p| (p - centre).length()),
            0.0,
            "distances of one patch, the largest of which bounds it; a tie changes nothing",
        );
        let lightest = smallest_exact(
            self.weights[..count].iter().copied(),
            f64::INFINITY,
            "weights of one patch, the lightest of which bounds it; a tie changes nothing",
        );
        // The largest centred difference and change of weight between the coefficients k0 and k1, accumulated.
        let step = |(centred, weight_change): (f64, f64), k0: usize, k1: usize| {
            let dw = self.weights[k1] - self.weights[k0];
            let d = self.points[k1] - self.points[k0] - centre * dw;
            (
                larger_exact(
                    centred,
                    d.length(),
                    "differences of one patch, the largest of which bounds it; a tie changes nothing",
                ),
                larger_exact(
                    weight_change,
                    dw.abs(),
                    "differences of one patch, the largest of which bounds it; a tie changes nothing",
                ),
            )
        };
        let (mut along_u, mut along_v) = ((0.0, 0.0), (0.0, 0.0));
        for i in 0..=a {
            for j in 0..=b {
                if i < a {
                    along_u = step(along_u, self.index(i, j), self.index(i + 1, j));
                }
                if j < b {
                    along_v = step(along_v, self.index(i, j), self.index(i, j + 1));
                }
            }
        }
        let r = self.region;
        Vec2::new(
            speed_bound(a, r.min.x, r.max.x, along_u.0, along_u.1, radius, lightest),
            speed_bound(b, r.min.y, r.max.y, along_v.0, along_v.1, radius, lightest),
        )
    }

    /// The Bernstein coefficients of the numerator of the normal, without constant positive factors: not rational
    /// Ñ = S_u × S_v of degree (2a − 1, 2b − 1); rational Ñ = w · (H_u × H_v) − w_v · (H_u × H) − w_u · (H × H_v) of
    /// degree (3a − 1, 3b − 1), which is S_u × S_v times w³. At a pole, on each side whose entry in `poles` (in the
    /// order of [`SurfaceSide`]) is set, the row of coefficients there is zero mathematically; it is set to zero and
    /// the factor t (or 1 − t) is divided out, which lowers the degree in that direction by one and keeps every
    /// direction.
    pub fn normal_coefficients(&self, poles: [bool; 4]) -> NormalBuffer {
        let (a, b) = (self.degree_u, self.degree_v);
        if a == 0 || b == 0 {
            return NormalBuffer::new(0, 0);
        }
        let mut out = with_places::<{ 2 * PATCH_CAPACITY }, _, _>(a * (b + 1) + (a + 1) * b, Vec3::ZERO, |places| {
            let (along_u, along_v) = places.split_at_mut(a * (b + 1));
            self.normal_of_differences(along_u, along_v)
        });
        for side in SurfaceSide::ALL {
            if poles[side.index()] {
                out.divide_pole(side);
            }
        }
        out
    }

    /// The numerator of [`Patch::normal_coefficients`] before the division at the poles, for a patch of degrees of at
    /// least 1. `along_u` and `along_v` take the differences of the neighbouring points along u, a (b + 1), and along v,
    /// (a + 1) b of them for the degrees (a, b).
    fn normal_of_differences(&self, along_u: &mut [Vec3], along_v: &mut [Vec3]) -> NormalBuffer {
        let (a, b) = (self.degree_u, self.degree_v);
        let points = &self.points[..(a + 1) * (b + 1)];
        for (slot, (from, to)) in along_u.iter_mut().zip(points.iter().zip(&points[b + 1..])) {
            *slot = *to - *from;
        }
        for (slots, row) in along_v.chunks_exact_mut(b).zip(points.chunks_exact(b + 1)) {
            for (slot, ends) in slots.iter_mut().zip(row.windows(2)) {
                *slot = ends[1] - ends[0];
            }
        }
        let (du, dv) = (VectorNet::new((a - 1, b), along_u), VectorNet::new((a, b - 1), along_v));
        if !self.rational {
            let mut out = NormalBuffer::new(2 * a - 1, 2 * b - 1);
            add_cross_product(&mut out.coefficients, du, dv);
            return out;
        }
        let mut out = NormalBuffer::new(3 * a - 1, 3 * b - 1);
        let h = VectorNet::new((a, b), points);
        let w = |i: usize, j: usize| self.weights[self.index(i, j)];
        let wu = |i: usize, j: usize| w(i + 1, j) - w(i, j);
        let wv = |i: usize, j: usize| w(i, j + 1) - w(i, j);
        // H_u × H_v: degree (2a − 1, 2b − 1), then times w.
        out.accumulate(&Grid::cross(du, dv), (a, b), w, 1.0);
        // H_u × H: degree (2a − 1, 2b), times w_v of degree (a, b − 1).
        out.accumulate(&Grid::cross(du, h), (a, b - 1), wv, -1.0);
        // H × H_v: degree (2a, 2b − 1), times w_u of degree (a − 1, b).
        out.accumulate(&Grid::cross(h, dv), (a - 1, b), wu, -1.0);
        out
    }
}

/// A polynomial with vector values in two parameters in Bernstein form over [0, 1]², by its degrees and coefficients:
/// coefficient (i, j) at i · (degree in v + 1) + j.
///
/// Invariant: (degree in u + 1)(degree in v + 1) coefficients. Established by [`VectorNet::new`].
#[derive(Clone, Copy, Debug)]
pub struct VectorNet<'a> {
    degrees: (usize, usize),
    coefficients: &'a [Vec3],
}

impl<'a> VectorNet<'a> {
    /// The polynomial of the `degrees` in u and in v with these coefficients.
    ///
    /// # Preconditions
    /// As many coefficients as the degrees ask for.
    pub fn new(degrees: (usize, usize), coefficients: &'a [Vec3]) -> VectorNet<'a> {
        assert!(
            coefficients.len() == (degrees.0 + 1) * (degrees.1 + 1),
            "a polynomial of the degrees {degrees:?} has {} coefficients, got {}",
            (degrees.0 + 1) * (degrees.1 + 1),
            coefficients.len()
        );
        VectorNet { degrees, coefficients }
    }
}

/// A vector in a register of four numbers: its coordinates and a place that adds nothing.
type Padded = [f64; 4];

/// The most vectors [`add_cross_product`] keeps besides its factors, each a net of at most the places of a patch
/// ([`PATCH_CAPACITY`]) in at most [`PATCH_POINTS`] rows and columns: the second factor twice, and the product. Two nets of
/// r₁ × c₁ and r₂ × c₂ places have a product of less than (r₁ + r₂)(c₁ + c₂) = r₁c₁ + r₂c₂ + r₁c₂ + r₂c₁.
const PRODUCT_PLACES: usize = 2 * PATCH_CAPACITY + 2 * PATCH_CAPACITY + 2 * PATCH_POINTS * PATCH_POINTS;

/// Adds to `values` the Bernstein coefficients of the cross product f × g, of the degrees of f plus those of g:
/// coefficient (i, j) at i · (its degree in v + 1) + j. Coefficient (i1, j1) of f and (i2, j2) of g add their cross
/// product to coefficient (i1 + i2, j1 + j2), weighted by binom(p, i1) binom(q, i2) / binom(p + q, i1 + i2) in u and as
/// much in v.
///
/// # Preconditions
/// `values` holds the places of the product; the factors have at most the places of a patch.
///
/// # Cost
/// A cross product and a weighted sum per pair of coefficients, the three coordinates at once in a register of four
/// numbers where the platform has it; the buffers on the stack, no allocation.
fn add_cross_product(values: &mut [Vec3], f: VectorNet<'_>, g: VectorNet<'_>) {
    let (rows, row) = (f.degrees.0 + g.degrees.0 + 1, f.degrees.1 + g.degrees.1 + 1);
    assert!(
        values.len() == rows * row,
        "a product of {rows} rows of {row} places, got {}",
        values.len()
    );
    // The normal of a bicubic patch, rational or not, and of a biquintic one, nearly every product there is: the same
    // function with its degrees
    // and weights as constants, for which the compiler unrolls the loops.
    match (f.degrees, g.degrees) {
        ((2, 3), (3, 2)) => {
            let weights = (
                PairWeights::<3, 4>::TABLE.as_flattened(),
                PairWeights::<4, 3>::TABLE.as_flattened(),
            );
            let mut places = [Padded::default(); product_places((2, 3), (3, 2))];
            add_cross_product_of(
                (2, 3),
                (3, 2),
                weights,
                values,
                f.coefficients,
                g.coefficients,
                &mut places,
            );
        }
        ((4, 5), (5, 4)) => {
            let weights = (
                PairWeights::<5, 6>::TABLE.as_flattened(),
                PairWeights::<6, 5>::TABLE.as_flattened(),
            );
            let mut places = [Padded::default(); product_places((4, 5), (5, 4))];
            add_cross_product_of(
                (4, 5),
                (5, 4),
                weights,
                values,
                f.coefficients,
                g.coefficients,
                &mut places,
            );
        }
        ((2, 3), (3, 3)) => {
            let weights = (
                PairWeights::<3, 4>::TABLE.as_flattened(),
                PairWeights::<4, 4>::TABLE.as_flattened(),
            );
            let mut places = [Padded::default(); product_places((2, 3), (3, 3))];
            add_cross_product_of(
                (2, 3),
                (3, 3),
                weights,
                values,
                f.coefficients,
                g.coefficients,
                &mut places,
            );
        }
        ((3, 3), (3, 2)) => {
            let weights = (
                PairWeights::<4, 4>::TABLE.as_flattened(),
                PairWeights::<4, 3>::TABLE.as_flattened(),
            );
            let mut places = [Padded::default(); product_places((3, 3), (3, 2))];
            add_cross_product_of(
                (3, 3),
                (3, 2),
                weights,
                values,
                f.coefficients,
                g.coefficients,
                &mut places,
            );
        }
        ((fu, fv), (gu, gv)) => {
            let (in_u, in_v) = ((fu + 1) * (gu + 1), (fv + 1) * (gv + 1));
            with_places::<{ 2 * PATCH_POINTS * PATCH_POINTS }, _, _>(in_u + in_v, 0.0, |weights| {
                let (in_u, in_v) = weights.split_at_mut(in_u);
                for (weights, f, g) in [(&mut *in_u, fu, gu), (&mut *in_v, fv, gv)] {
                    for (k, weight) in weights.iter_mut().enumerate() {
                        *weight = bernstein_pair_weight((f, k / (g + 1)), (g, k % (g + 1)));
                    }
                }
                let (of_f, of_g, weights) = ((fu, fv), (gu, gv), (&*in_u, &*in_v));
                with_places::<PRODUCT_PLACES, _, _>(product_places(of_f, of_g), Padded::default(), |places| {
                    add_cross_product_of(of_f, of_g, weights, values, f.coefficients, g.coefficients, places);
                });
            });
        }
    }
}

/// How many vectors [`add_cross_product_of`] keeps for two nets of these degrees: the second twice, and the product.
const fn product_places((fu, fv): (usize, usize), (gu, gv): (usize, usize)) -> usize {
    2 * (gu + 1) * (gv + 1) + (fu + gu + 1) * (fv + gv + 1)
}

/// The weights of the pairs of coefficients of two Bernstein polynomials with `F` and `G` coefficients, as constants.
struct PairWeights<const F: usize, const G: usize>;

impl<const F: usize, const G: usize> PairWeights<F, G> {
    /// [`bernstein_pair_weight`] of coefficient i of the first with coefficient j of the second at `[i][j]`.
    const TABLE: [[f64; G]; F] = {
        let mut table = [[0.0; G]; F];
        let mut i = 0;
        while i < F {
            let mut j = 0;
            while j < G {
                table[i][j] = bernstein_pair_weight((F - 1, i), (G - 1, j));
                j += 1;
            }
            i += 1;
        }
        table
    };
}

/// [`add_cross_product`] of two nets of the degrees (`fu`, `fv`) and (`gu`, `gv`) with the coefficients `f` and `g`,
/// with the weights of the pairs in u and in v ([`bernstein_pair_weight`]), that of coefficient i of f with j of g at
/// i · (degree of g + 1) + j, in the [`product_places`] `places`, all 0. Inlined at every call, for the calls whose
/// degrees are constants.
#[inline(always)]
fn add_cross_product_of(
    (fu, fv): (usize, usize),
    (gu, gv): (usize, usize),
    (in_u, in_v): (&[f64], &[f64]),
    values: &mut [Vec3],
    f: &[Vec3],
    g: &[Vec3],
    places: &mut [Padded],
) {
    let (nu, nv) = (fu + gu, fv + gv);
    let (of_f, of_g, count) = ((fu + 1) * (fv + 1), (gu + 1) * (gv + 1), (nu + 1) * (nv + 1));
    let (f, g, values) = (&f[..of_f], &g[..of_g], &mut values[..count]);
    let (in_u, in_v) = (&in_u[..(fu + 1) * (gu + 1)], &in_v[..(fv + 1) * (gv + 1)]);
    // The coefficients of g as (z, x, y) and as (y, z, x), and those of the product.
    let (second, product) = places.split_at_mut(2 * of_g);
    let (zxy, yzx) = second.split_at_mut(of_g);
    for k in 0..of_g {
        let b = g[k];
        (zxy[k], yzx[k]) = ([b.z, b.x, b.y, 0.0], [b.y, b.z, b.x, 0.0]);
    }
    for (i1, (first, in_u)) in f.chunks_exact(fv + 1).zip(in_u.chunks_exact(gu + 1)).enumerate() {
        let second = zxy.chunks_exact(gv + 1).zip(yzx.chunks_exact(gv + 1));
        for (i2, ((zxy, yzx), in_u)) in second.zip(in_u).enumerate() {
            let sums = &mut product[(i1 + i2) * (nv + 1)..][..nv + 1];
            for (j1, (a, in_v)) in first.iter().zip(in_v.chunks_exact(gv + 1)).enumerate() {
                let (a_yzx, a_zxy) = ([a.y, a.z, a.x, 0.0], [a.z, a.x, a.y, 0.0]);
                let sums = &mut sums[j1..][..gv + 1];
                for (((sum, in_v), zxy), yzx) in sums.iter_mut().zip(in_v).zip(zxy).zip(yzx) {
                    let weight = in_u * in_v;
                    *sum = std::array::from_fn(|l| sum[l] + (a_yzx[l] * zxy[l] - a_zxy[l] * yzx[l]) * weight);
                }
            }
        }
    }
    for k in 0..count {
        let sum = product[k];
        values[k] = values[k] + Vec3::new(sum[0], sum[1], sum[2]);
    }
}

/// A grid of Bernstein coefficients in two directions, the product of two factors: of a rational normal, or of the
/// normal of a quarter of a blend surface; (degree_u + 1)(degree_v + 1) places.
struct Grid {
    degree_u: usize,
    degree_v: usize,
    values: Vec<Vec3>,
}

impl Grid {
    /// The cross product f × g ([`add_cross_product`]), of the degrees of both together.
    ///
    /// # Preconditions
    /// The factors have at most the places of a patch.
    ///
    /// # Cost
    /// That of [`add_cross_product`]; one allocation of the places of the product.
    fn cross(f: VectorNet<'_>, g: VectorNet<'_>) -> Grid {
        let (degree_u, degree_v) = (f.degrees.0 + g.degrees.0, f.degrees.1 + g.degrees.1);
        let mut grid = Grid {
            degree_u,
            degree_v,
            values: vec![Vec3::ZERO; (degree_u + 1) * (degree_v + 1)],
        };
        add_cross_product(&mut grid.values, f, g);
        grid
    }

    /// The coefficients in their order.
    fn coefficients(&self) -> impl Iterator<Item = Vec3> + Clone + '_ {
        self.values.iter().copied()
    }
}

/// The Bernstein coefficients of a numerator of the normal of a patch.
///
/// Invariant: `coefficients` holds (degree_u + 1)(degree_v + 1) places, row by row. Established by
/// [`Patch::normal_coefficients`].
///
/// # Cost
/// One allocation of 24 bytes per coefficient: 864 bytes for a non-rational bicubic patch.
#[derive(Clone, Debug)]
pub struct NormalBuffer {
    degree_u: usize,
    degree_v: usize,
    coefficients: Vec<Vec3>,
}

impl NormalBuffer {
    /// Zero coefficients of the given degrees.
    fn new(degree_u: usize, degree_v: usize) -> NormalBuffer {
        NormalBuffer {
            degree_u,
            degree_v,
            coefficients: vec![Vec3::ZERO; (degree_u + 1) * (degree_v + 1)],
        }
    }

    fn index(&self, i: usize, j: usize) -> usize {
        i * (self.degree_v + 1) + j
    }

    /// Adds `sign` times the product of `grid` with the scalar polynomial of degree `s` and coefficients `scalar`.
    ///
    /// # Preconditions
    /// The degrees of the grid plus `s` are those of the buffer.
    fn accumulate(&mut self, grid: &Grid, s: (usize, usize), scalar: impl Fn(usize, usize) -> f64, sign: f64) {
        assert!(
            grid.degree_u + s.0 == self.degree_u && grid.degree_v + s.1 == self.degree_v,
            "a product of degree ({}, {}) accumulates into a buffer of the same degree",
            grid.degree_u + s.0,
            grid.degree_v + s.1
        );
        with_places::<{ NORMAL_POINTS * PATCH_POINTS }, _, _>((grid.degree_v + 1) * (s.1 + 1), 0.0, |in_v| {
            for (j1, in_v) in in_v.chunks_exact_mut(s.1 + 1).enumerate() {
                for (j2, weight) in in_v.iter_mut().enumerate() {
                    *weight = bernstein_pair_weight((grid.degree_v, j1), (s.1, j2));
                }
            }
            self.accumulate_weighted(grid, s, scalar, sign, in_v);
        });
    }

    /// [`NormalBuffer::accumulate`] with the weights of the pairs in v ([`bernstein_pair_weight`]), that of column j1 of
    /// the grid with j2 of the scalar polynomial at j1 · (its degree in v + 1) + j2.
    fn accumulate_weighted(
        &mut self,
        grid: &Grid,
        s: (usize, usize),
        scalar: impl Fn(usize, usize) -> f64,
        sign: f64,
        in_v: &[f64],
    ) {
        let row = self.degree_v + 1;
        for (i1, values) in grid.values.chunks_exact(grid.degree_v + 1).enumerate() {
            for i2 in 0..=s.0 {
                let in_u = bernstein_pair_weight((grid.degree_u, i1), (s.0, i2));
                let sums = &mut self.coefficients[(i1 + i2) * row..][..row];
                for (j1, (value, in_v)) in values.iter().zip(in_v.chunks_exact(s.1 + 1)).enumerate() {
                    for (j2, (sum, in_v)) in sums[j1..].iter_mut().zip(in_v).enumerate() {
                        *sum = *sum + *value * (scalar(i2, j2) * in_u * in_v * sign);
                    }
                }
            }
        }
    }

    /// Divides the factor of a pole out: at VMin, with n the degree in v, m_{k, l−1} = n / l · c_{k, l} for l = 1 … n,
    /// because b_l^n(t) = n / l · t · b_{l−1}^{n−1}(t); at VMax m_{k, l} = n / (n − l) · c_{k, l} for l = 0 … n − 1,
    /// because b_l^n(t) = n / (n − l) · (1 − t) · b_l^{n−1}(t); in u likewise.
    pub(crate) fn divide_pole(&mut self, side: SurfaceSide) {
        let (nu, nv) = (self.degree_u, self.degree_v);
        match side {
            SurfaceSide::VMin | SurfaceSide::VMax => {
                if nv == 0 {
                    return;
                }
                let old = std::mem::take(&mut self.coefficients);
                let at = |i: usize, j: usize| old[i * (nv + 1) + j];
                *self = NormalBuffer::new(nu, nv - 1);
                for i in 0..=nu {
                    for l in 0..nv {
                        let v = if side == SurfaceSide::VMin {
                            at(i, l + 1) * (nv as f64 / (l + 1) as f64)
                        } else {
                            at(i, l) * (nv as f64 / (nv - l) as f64)
                        };
                        let k = self.index(i, l);
                        self.coefficients[k] = v;
                    }
                }
            }
            SurfaceSide::UMin | SurfaceSide::UMax => {
                if nu == 0 {
                    return;
                }
                let old = std::mem::take(&mut self.coefficients);
                let at = |i: usize, j: usize| old[i * (nv + 1) + j];
                *self = NormalBuffer::new(nu - 1, nv);
                for l in 0..nu {
                    for j in 0..=nv {
                        let v = if side == SurfaceSide::UMin {
                            at(l + 1, j) * (nu as f64 / (l + 1) as f64)
                        } else {
                            at(l, j) * (nu as f64 / (nu - l) as f64)
                        };
                        let k = self.index(l, j);
                        self.coefficients[k] = v;
                    }
                }
            }
        }
    }

    /// The degrees in u and in v.
    pub fn degrees(&self) -> (usize, usize) {
        (self.degree_u, self.degree_v)
    }

    /// The coefficient (i, j).
    ///
    /// # Preconditions
    /// i and j within the degrees.
    pub fn at(&self, i: usize, j: usize) -> Vec3 {
        assert!(
            i <= self.degree_u && j <= self.degree_v,
            "a coefficient within the degrees ({}, {}), got ({i}, {j})",
            self.degree_u,
            self.degree_v
        );
        self.coefficients[self.index(i, j)]
    }

    /// The coefficients in their order.
    pub fn coefficients(&self) -> impl Iterator<Item = Vec3> + Clone + '_ {
        self.coefficients.iter().copied()
    }

    /// The cone around all coefficients (see [`coefficient_cone_within`]); no statement where they do not lie within
    /// π/2 of the axis.
    pub fn cone(&self) -> NormalCone {
        cone_of(self.coefficients())
    }

    /// The same numerator over `part` ⊆ `region`, the region it is in Bernstein form over, with de Casteljau first in
    /// u, then in v. The coefficients over the part are those of the numerator itself, not of the numerator of the
    /// part laid over [0, 1]², which is the numerator times the width of the part in each direction relative to
    /// that of the region and vanishes where the part has none: so a part of no width, a line in the parameter plane,
    /// has the normals along that line, and one of a small width those of the surface to the rounding of convex
    /// combinations, which do not lose the digits that the differences of the points of a small part do.
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane the coefficients of this buffer are in Bernstein form over.
    /// - `part`: the part of it to restrict the numerator to; it may have no width in either direction.
    ///
    /// # Returns
    /// The buffer of the same degrees over `part`.
    ///
    /// # Preconditions
    /// `region` has a positive width in both directions and holds `part`.
    ///
    /// # Cost
    /// Per column and row two steps of de Casteljau, O(degree³) for the buffer; one copy of the buffer.
    pub fn cut(&self, region: Box2, part: Box2) -> NormalBuffer {
        let nv = self.degree_v + 1;
        let mut out = self.clone();
        cut_coefficients(
            &mut out.coefficients,
            &mut [],
            nv,
            (region.min.x, region.max.x),
            (part.min.x, part.max.x),
        );
        // The coefficients of a row, along v, lie side by side.
        for row in out.coefficients.chunks_exact_mut(nv) {
            cut_coefficients(row, &mut [], 1, (region.min.y, region.max.y), (part.min.y, part.max.y));
        }
        out
    }

    /// How much the numerator changes against a direction along one parameter: the largest difference of c · m between
    /// two coefficients on one line of them in that direction, a bound of the change of n · m along any parameter line.
    ///
    /// # Parameters
    /// - `m`: the direction the numerator is measured against.
    /// - `axis`: the direction of the parameter plane.
    ///
    /// # Returns
    /// The largest change, 0 where the numerator does not depend on that parameter.
    ///
    /// # Cost
    /// A product per coefficient, no allocation.
    pub(crate) fn change(&self, m: Vec3, axis: ParameterAxis) -> f64 {
        let (lines, places) = match axis {
            ParameterAxis::U => (self.degree_v, self.degree_u),
            ParameterAxis::V => (self.degree_u, self.degree_v),
        };
        let at = |line: usize, place: usize| match axis {
            ParameterAxis::U => self.coefficients[self.index(place, line)].dot(m),
            ParameterAxis::V => self.coefficients[self.index(line, place)].dot(m),
        };
        let change = |line: usize| {
            let first = at(line, 0);
            let (low, high) = (1..=places).fold((first, first), |(low, high), place| {
                let value = at(line, place);
                (
                    smaller_exact(
                        low,
                        value,
                        "values of one line of coefficients, the lowest; a tie changes nothing",
                    ),
                    larger_exact(
                        high,
                        value,
                        "values of one line of coefficients, the highest; a tie changes nothing",
                    ),
                )
            });
            high - low
        };
        largest_exact(
            (0..=lines).map(change),
            0.0,
            "changes along the lines of one net, the largest of which bounds them; a tie changes nothing",
        )
    }

    /// The size of the numerator over the piece: the largest length of a coefficient. Every coefficient is a sum of
    /// products of differences of control points, so its rounding follows the size of its terms, which the largest
    /// coefficient bounds up to a small factor, and not the length of the coefficient itself, which cancels.
    ///
    /// # Returns
    /// The largest length of a coefficient, 0 for a buffer without any.
    ///
    /// # Cost
    /// A square root per coefficient, no allocation.
    pub fn size(&self) -> f64 {
        largest_exact(
            self.coefficients().map(|c| c.length()),
            0.0,
            "lengths of the coefficients of one numerator, the largest of which is its size; a tie changes nothing",
        )
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::{Box3, bernstein_value_and_slope};

    use super::*;

    #[test]
    fn a_piece_stands_still_where_a_move_of_its_points_would_take_its_direction() {
        const APART: f64 = 1e-6;
        let line = |points: &[(f64, f64)]| -> Vec<Vec2> { points.iter().map(|&(x, y)| Vec2::new(x, y)).collect() };
        // (control points, whether they give no direction once they are moved by APART)
        let cases = [
            // Straight on, a bend, and a turn whose sides lie far apart.
            (line(&[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]), false),
            (line(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]), false),
            (line(&[(0.0, 0.0), (40.0, 0.0), (20.0, 1e-3)]), false),
            // Out and back on itself, exactly, within the bound and beyond it.
            (line(&[(0.0, 0.0), (40.0, 0.0), (20.0, 0.0)]), true),
            (line(&[(0.0, 0.0), (40.0, 0.0), (20.0, 0.1 * APART)]), true),
            (line(&[(0.0, 0.0), (40.0, 0.0), (20.0, 100.0 * APART)]), false),
            // A cusp of a cubic: its middle half stands still at one place, also off the middle of the parameter.
            (line(&[(0.0, 0.0), (10.0, 10.0), (0.0, 10.0), (10.0, 0.0)]), true),
            (line(&[(0.0, 0.0), (10.0, 10.0), (0.01, 10.0), (10.0, 0.0)]), false),
            // Two control points on one another at an end.
            (line(&[(0.0, 0.0), (0.1 * APART, 0.0), (5.0, 5.0)]), true),
            (line(&[(0.0, 0.0), (100.0 * APART, 0.0), (5.0, 5.0)]), false),
        ];
        for (points, expected) in cases {
            for turn in [0.0, 0.3, 1.234, 4.0] {
                let (sin, cos) = pm_numerics::sin_cos(turn);
                let turned: Vec<Vec2> = points
                    .iter()
                    .map(|p| Vec2::new(100.0 + cos * p.x - sin * p.y, sin * p.x + cos * p.y))
                    .collect();
                let there = Segment::polynomial(0.0, 1.0, &turned);
                let back: Vec<Vec2> = turned.iter().rev().copied().collect();
                let back = Segment::polynomial(0.0, 1.0, &back);
                assert_eq!(
                    there.stands_still_within(APART),
                    expected,
                    "{points:?} turned by {turn}"
                );
                assert_eq!(
                    back.stands_still_within(APART),
                    expected,
                    "{points:?} back, turned by {turn}"
                );
            }
        }
    }

    #[test]
    fn a_piece_whose_derivative_is_as_long_as_the_move_of_its_points_is_told() {
        // A cubic whose last two control points lie 1.7 times the bound apart, 30 mm off the origin: at its end the
        // derivative is within what a move of the points changes it by, and only there. Its control points, halved
        // until they lie that near to each other, would be told apart by their rounding alone.
        const APART: f64 = 1e-6;
        let points = [
            Vec3::new(-77.03671920937175, -86.1937015451255, 0.0),
            Vec3::new(-58.20209089114375, -84.00236342010584, 0.0),
            Vec3::new(11.89059468074455, 26.592979013633418, 0.0),
            Vec3::new(26.768188164286343, -11.615422959495207, 0.0),
            Vec3::new(26.768188016751555, -11.615424630971953, 0.0),
        ];
        let start = Vec3::new(-91.2277051252537, -87.84476935191593, 0.0);
        let knots = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.6940498126085068,
            0.9211601175776796,
            1.0,
            1.0,
            1.0,
            1.0,
        ];
        let control = std::iter::once(start).chain(points).collect();
        let knots = crate::KnotVector::new(3, knots.to_vec(), false).expect("a clamped cubic");
        let curve = crate::NurbsCurve::new(std::sync::Arc::new(knots), control, Vec::new()).expect("regular");
        assert!(curve.stands_still_within(APART));
        assert!(!curve.stands_still_within(APART / 2.0));
    }

    #[test]
    fn a_kept_patch_comes_back_with_its_degrees_its_places_and_its_weights() {
        for rational in [false, true] {
            let mut patch = Patch::new(3, 2, Box2::new(Vec2::new(0.0, -1.0), Vec2::new(2.0, 1.0)), rational);
            for k in 0..12 {
                patch.points[k] = Vec3::new(k as f64, 0.5 * k as f64, 1.0 - k as f64);
                if rational {
                    patch.weights[k] = 1.0 + 0.1 * k as f64;
                }
            }
            let kept = patch.kept();
            assert_eq!(kept.points.len(), 12, "the places its degrees use and no more");
            assert_eq!(kept.weights.is_some(), rational);
            assert_eq!(format!("{:?}", kept.patch()), format!("{patch:?}"));
        }
    }

    #[test]
    fn the_blossom_on_middles_holds_that_on_ranges_inside_the_piece_and_beyond() {
        // The special case against the general one: per part, inside the piece and reaching beyond it on either side,
        // the coefficients on middles with a radius meet those of the blossom in interval arithmetic, are not much
        // wider, and hold the coefficients of choices of the controls within their ranges.
        let (t0, t1) = (0.5, 2.0);
        let middles: [Vec3; 6] = std::array::from_fn(|i| {
            let x = i as f64;
            Vec3::new(1.0 + 0.3 * x, -0.7 * x + 0.05 * x * x, 2.0 - 0.1 * x * x * x)
        });
        let radius = 1e-9;
        let controls: [[Range; 3]; 6] =
            std::array::from_fn(|i| middles[i].coordinates().map(|c| Range::around(c, radius)));
        for part in [(0.5, 2.0), (0.7, 1.1), (1.9, 2.0), (0.2, 0.9), (1.5, 2.6), (0.0, 3.0)] {
            let mut around = [[Range::point(0.0); 3]; 6];
            continued_controls_around((t0, t1), &controls, part, &mut around);
            let mut ranges = [[Range::point(0.0); 3]; 6];
            continued_controls(
                (Range::point(t0), Range::point(t1)),
                &controls,
                part,
                &mut ranges,
                |p, q, t: Range| {
                    let left = Range::point(1.0).minus(t);
                    std::array::from_fn(|i| p[i].times(left).plus(q[i].times(t)))
                },
            );
            for (a, r) in around.iter().zip(&ranges) {
                for d in 0..3 {
                    assert!(a[d].meet_exact(r[d]).is_some(), "{part:?}: {a:?} meets {r:?}");
                    let (wa, wr) = (a[d].hi() - a[d].lo(), r[d].hi() - r[d].lo());
                    assert!(wa <= 2.0 * wr + 1e-13, "{part:?}: {wa} against {wr}");
                }
            }
            for corner in 0..4_usize {
                let chosen: Vec<Vec3> = middles
                    .iter()
                    .enumerate()
                    .map(|(i, m)| {
                        let sign = if (i + corner) % 2 == 0 { 1.0 } else { -1.0 };
                        *m + Vec3::new(sign, -sign, sign) * (radius * 0.9)
                    })
                    .collect();
                let continued = Segment::polynomial(t0, t1, &chosen).continued_over(part.0, part.1);
                for (a, c) in around.iter().zip(&continued.points[..6]) {
                    for (d, x) in c.coordinates().into_iter().enumerate() {
                        let slack = 1e-13 * (1.0 + x.abs());
                        assert!(
                            a[d].lo() - slack <= x && x <= a[d].hi() + slack,
                            "{part:?}: {x} in {:?}",
                            a[d]
                        );
                    }
                }
            }
        }
    }

    /// The special case against the general one: the value by the basis shares a point with the coefficients of the
    /// polynomial over [x, x] by de Casteljau ([`blossoms_around`]), which are all its value, and holds the values of
    /// choices of the argument within its radius, inside [0, 1] and beyond it. Inside [0, 1], where the weights are
    /// positive and sum to one, its bound counts the width of the argument by the spread of the coefficients from the
    /// first and de Casteljau by the differences of neighbours, at most the degree times less.
    #[test]
    fn the_value_by_a_shared_basis_is_the_value_by_de_casteljau() {
        let controls: [[f64; 3]; 6] = std::array::from_fn(|i| {
            let x = i as f64;
            [100.0 + 0.3 * x, -0.7 * x + 0.05 * x * x, 2.0 - 0.1 * x * x * x]
        });
        let exact = controls.map(|c| (c, UpperBound::ZERO));
        for (x, rx) in [
            (0.0, 0.0),
            (0.3, 1e-12),
            (0.5, 1e-10),
            (1.0, 0.0),
            (-0.4, 1e-11),
            (1.7, 1e-11),
        ] {
            let at = (x, UpperBound::new(rx));
            let (value, bound) = BasisAround::<6>::at(at).value(&controls);
            let mut row = exact;
            blossoms_around(&exact, [at, at], &mut row);
            let (general, general_bound) = row[0];
            // A few roundings of the size of the coefficients, the order of the bounds of both.
            let rounding = 1e-13;
            for d in 0..3 {
                assert!(
                    (value[d] - general[d]).abs() <= bound.value() + general_bound.value(),
                    "{x}: {value:?} ± {bound:?} against {general:?} ± {general_bound:?}"
                );
            }
            let degree = 5.0;
            assert!(
                !(0.0..=1.0).contains(&x) || bound.value() <= degree * general_bound.value() + rounding,
                "{x}: {bound:?} against {general_bound:?}"
            );
            let points: Vec<Vec3> = controls.iter().map(|c| Vec3::new(c[0], c[1], c[2])).collect();
            for t in [x - rx * 0.9, x, x + rx * 0.9] {
                let exact = Segment::polynomial(0.0, 1.0, &points).continued_over(t, t).points[0];
                for (d, c) in exact.coordinates().into_iter().enumerate() {
                    assert!(
                        (c - value[d]).abs() <= bound.value() + 1e-13 * (1.0 + c.abs()),
                        "{x}: {c} against {value:?} ± {bound:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_hermite_piece_meets_the_derivatives_at_both_ends_and_is_the_quintic_of_the_pieces_at_degree_five() {
        let start = [
            Vec2::new(1.0, 2.0),
            Vec2::new(0.5, -1.0),
            Vec2::new(3.0, 0.25),
            Vec2::new(-2.0, 1.5),
        ];
        let end = [
            Vec2::new(4.0, -1.0),
            Vec2::new(-0.5, 2.0),
            Vec2::new(1.0, -4.0),
            Vec2::new(0.75, 0.5),
        ];
        let (t0, t1) = (0.5, 2.0);
        // The septic: every derivative up to the third at both ends, from the hodographs.
        let septic = Segment::hermite(t0, t1, &start, &end);
        assert_eq!(septic.degree(), 7);
        let mut derivative = septic;
        for k in 0..4 {
            assert!(
                (derivative.value(t0) - start[k]).length() < 1e-11,
                "order {k} at the start"
            );
            assert!((derivative.value(t1) - end[k]).length() < 1e-11, "order {k} at the end");
            derivative = derivative.hodograph();
        }
        // At degree 5 it is the quintic of the pieces of a traced curve.
        let quintic = Segment::hermite(t0, t1, &start[..3], &end[..3]);
        let points = crate::hermite_points(t1 - t0, [start[0], start[1], start[2]], [end[0], end[1], end[2]]);
        for (k, p) in points.iter().enumerate() {
            assert!((quintic.points[k] - *p).length() < 1e-14, "point {k}");
        }
    }

    fn cubic() -> Segment<Vec2> {
        Segment::polynomial(
            0.0,
            2.0,
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(1.0, 2.0),
                Vec2::new(3.0, 2.0),
                Vec2::new(4.0, 0.0),
            ],
        )
    }

    /// The Bernstein form at t by de Casteljau, projected.
    fn eval<P: VectorSpace>(s: &Segment<P>, t: f64) -> P {
        let x = (t - s.t0) / (s.t1 - s.t0);
        let (point, _) = bernstein_value_and_slope(&s.points[..=s.degree], x);
        let (weight, _) = bernstein_value_and_slope(&s.weights[..=s.degree], x);
        point * (1.0 / weight)
    }

    /// Eight control points of a clamped cubic B-spline with the knots 0 0 0 0 1 2 3 4 5 5 5 5: the interval [2, 3]
    /// (span 5) has the uniform knots 0 1 2 3 4 5 around it, as the segment of a uniform B-spline has.
    fn uniform_spline_points() -> [Vec3; 8] {
        std::array::from_fn(|i| Vec3::new(i as f64, ((i * i) % 5) as f64, ((3 * i) % 7) as f64 * 0.5))
    }

    /// The Bernstein coefficients of the segment of a uniform cubic B-spline with the control points `p`.
    fn uniform_cubic_bezier(p: &[Vec3; 4]) -> [Vec3; 4] {
        UNIFORM_CUBIC_BEZIER_WEIGHTS.map(|row| row.iter().zip(p).fold(Vec3::ZERO, |sum, (&w, &q)| sum + q * w))
    }

    #[test]
    fn the_uniform_cubic_segment_is_the_extraction_from_uniform_knots() {
        let knots = KnotVector::new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0, 5.0, 5.0],
            false,
        )
        .expect("valid knots");
        let points = uniform_spline_points();
        let span = 5;
        let general = Segment::extracted(&knots, span, |i| points[i as usize], |_| 1.0, false);
        let special = uniform_cubic_bezier(&[points[span - 3], points[span - 2], points[span - 1], points[span]]);
        for (k, b) in special.iter().enumerate() {
            assert!((*b - general.points[k]).length() < 1e-14, "coefficient {k}");
        }
    }

    #[test]
    fn the_rows_of_the_uniform_cubic_weights_sum_to_one() {
        for row in UNIFORM_CUBIC_BEZIER_WEIGHTS {
            assert!((row.iter().sum::<f64>() - 1.0).abs() < 1e-15);
        }
    }

    #[test]
    fn the_uniform_cubic_segment_is_affine_invariant_and_ends_at_the_knots() {
        // Equal control points give that point four times; the ends are the points of the B-spline at its knots.
        let p = Vec3::new(1.0, -2.0, 3.0);
        for b in uniform_cubic_bezier(&[p; 4]) {
            assert!((b - p).length() < 1e-15);
        }
        let [a, b, c, d] = [Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(1.0, 1.0, 1.0)];
        let segment = uniform_cubic_bezier(&[a, b, c, d]);
        assert!((segment[0] - (a + b * 4.0 + c) * (1.0 / 6.0)).length() < 1e-15);
        assert!((segment[3] - (b + c * 4.0 + d) * (1.0 / 6.0)).length() < 1e-15);
        // The second end of one segment is the first end of the next: the B-spline is continuous.
        let next = uniform_cubic_bezier(&[b, c, d, a]);
        assert!((segment[3] - next[0]).length() < 1e-15);
    }

    #[test]
    #[should_panic(expected = "the ends must be finite and ordered")]
    fn polynomial_controls_require_an_ordered_interval() {
        Segment::polynomial(0.0, 1.0, &[Vec3::ZERO]).polynomial_controls_over::<1>((1.0, 0.0), |_, _| {});
    }

    #[test]
    #[should_panic(expected = "a finite span of positive width")]
    fn polynomial_controls_require_a_domain_of_positive_width() {
        Segment::polynomial(1.0, 1.0, &[Vec3::ZERO]).polynomial_controls_over::<1>((0.0, 1.0), |_, _| {});
    }

    #[test]
    fn the_balanced_row_encloses_the_blossom_of_every_restricted_coefficient() {
        let points = std::array::from_fn::<_, SEGMENT_CAPACITY, _>(|i| Range::point(1.0 / (i + 1) as f64));
        let interpolate = |p: Range, q: Range, t: Range| p.times(Range::point(1.0).minus(t)).plus(q.times(t));
        for n in 0..SEGMENT_CAPACITY {
            let controls = &points[..=n];
            for (a, b) in [(-0.2, 1.4), (0.25, 0.25_f64.next_up()), (0.5, 0.5), (0.0, 1.0)] {
                let (a, b) = (Range::point(a), Range::point(b));
                let mut out = points;
                controls_at(controls, (a, b), &mut out, interpolate);
                for (k, &actual) in out[..=n].iter().enumerate() {
                    let args = (0..n).map(|i| if i < n - k { a } else { b });
                    let direct = blossom_on(controls, args, interpolate);
                    assert!(direct.meet_exact(actual).is_some(), "degree {n}, coefficient {k}");
                }
            }
        }
    }

    #[test]
    fn balanced_blossoms_reproduce_an_affine_polynomial_at_every_degree() {
        // Controls i at degree n give n·t. The two dyadic endpoints keep
        // the sum of the blossom arguments exactly representable.
        let points = std::array::from_fn::<_, SEGMENT_CAPACITY, _>(|i| i as f64);
        let (a, b) = (-0.5, 1.5);
        for n in 0..SEGMENT_CAPACITY {
            let mut out = points;
            controls_at(&points[..=n], (a, b), &mut out, |p, q, t| p * (1.0 - t) + q * t);
            for (k, &actual) in out[..=n].iter().enumerate() {
                assert_eq!(actual, (n - k) as f64 * a + k as f64 * b);
            }
        }
    }

    #[test]
    fn the_shared_steps_of_a_continuation_give_each_independent_blossom() {
        let points = std::array::from_fn::<_, SEGMENT_CAPACITY, _>(|i| {
            let t = i as f64;
            Vec3::new(t, t * t, 1.0 / (1.0 + t))
        });
        for n in 0..SEGMENT_CAPACITY {
            let piece = Segment::polynomial(-2.0, 3.0, &points[..=n]);
            for (a, b) in [(-3.0, 5.0), (0.25, 0.25_f64.next_up()), (-0.5, 1.25)] {
                let continued = piece.continued_over(a, b);
                for k in 0..=n {
                    let args: Vec<_> = (0..n).map(|i| if i < n - k { a } else { b }).collect();
                    assert_eq!(continued.points[k], piece.blossom(&args));
                }
            }
        }
    }

    #[test]
    fn exact_intervals_compare_the_controls_of_polynomials_on_different_spans() {
        // C(t) = (t, t², 1) over [0, 1] and [−1, 2]. The second coefficient of t² on [a,b]
        // is ab, including when a and b are only one representable number apart.
        let p = Segment::polynomial(0.0, 1.0, &[Vec3::Z, Vec3::new(0.5, 0.0, 1.0), Vec3::new(1.0, 1.0, 1.0)]);
        for piece in [p, p.continued_over(-1.0, 2.0)] {
            for (a, b) in [(-2.0, 3.0), (0.5, 0.5_f64.next_up()), (0.25, 0.25), (0.0, 1.0)] {
                let expected = [
                    vec![
                        Vec3::new(a, a * a, 1.0),
                        Vec3::new((a + b) / 2.0, a * b, 1.0),
                        Vec3::new(b, b * b, 1.0),
                    ],
                    vec![Vec3::new(1.0, 2.0 * a, 0.0), Vec3::new(1.0, 2.0 * b, 0.0)],
                    vec![Vec3::Y * 2.0],
                    vec![Vec3::ZERO],
                ];
                let mut count = 0;
                let gaps = piece.compare_polynomial_controls_over::<4>(&p, (a, b), |k, both| {
                    assert_eq!(k, count);
                    count += 1;
                    for (controls, radius) in both.points.iter().zip(both.radii) {
                        assert_eq!(controls.len(), expected[k].len());
                        assert!(radius.value() < 1e-12);
                        for (control, point) in controls.iter().zip(&expected[k]) {
                            for (i, c) in control.iter().enumerate() {
                                assert!((c - point[i]).abs() <= radius.value(), "{k} {c} {point:?} {radius:?}");
                            }
                        }
                    }
                });
                assert_eq!(count, expected.len());
                assert!(gaps.into_iter().all(|d| d.value() < 1e-11));
            }
        }
    }

    /// The comparison on numbers against the enclosures in interval arithmetic of the same coefficients: both hold the
    /// exact ones, so they meet, and the distances agree to rounding, for every degree of a piece, inside, across and a
    /// tenth beyond the pieces. A piece compared over its own range keeps its coefficients as they stand.
    #[test]
    fn a_comparison_on_numbers_agrees_with_the_one_in_interval_arithmetic() {
        const K: usize = 3;
        let points = |shift: f64| {
            std::array::from_fn::<_, SEGMENT_CAPACITY, _>(|i| {
                let t = i as f64 + shift;
                Vec3::new(40.0 * t, 7.0 * t * t, 100.0 / (1.0 + t))
            })
        };
        for n in 0..SEGMENT_CAPACITY {
            let p = Segment::polynomial(-1.0, 2.5, &points(0.0)[..=n]);
            let q = Segment::polynomial(-0.8, 2.3, &points(0.25)[..=n]);
            for part in [(0.5, 1.5), (-1.0, 2.5), (-0.8, 2.3), (1.9, 2.75), (0.7, 0.7)] {
                let mut enclosed = [(); 2].map(|_| Vec::new());
                for (piece, orders) in [&p, &q].into_iter().zip(&mut enclosed) {
                    piece.polynomial_controls_over::<K>(part, |_, cs| orders.push(cs.to_vec()));
                }
                // The rounding counts by the size of the derivatives and, beyond a piece, by its continuation.
                let mut sizes = [0.0_f64; K];
                let gaps = p.compare_polynomial_controls_over::<K>(&q, part, |k, both| {
                    for (i, controls) in enclosed.iter().enumerate() {
                        assert_eq!(both.points[i].len(), controls[k].len());
                        for (c, range) in both.points[i].iter().zip(&controls[k]) {
                            for d in 0..3 {
                                let here = Range::around(c[d], both.radii[i].value());
                                assert!(
                                    here.meet_exact(range[d]).is_some(),
                                    "{n} {part:?} {k}: {here:?} {range:?}"
                                );
                            }
                        }
                        let largest = controls[k].iter().flatten().fold(0.0, |m: f64, r| m.max(r.hi().abs()));
                        sizes[k] = sizes[k].max(largest);
                        assert!(
                            both.radii[i].value() <= 1e-9 * (1.0 + largest),
                            "{n} {part:?} {k} {:?}",
                            both.radii
                        );
                    }
                });
                for k in 0..K {
                    let general = enclosed[0][k]
                        .iter()
                        .zip(&enclosed[1][k])
                        .map(|(a, b)| UpperBound::length_over::<3>(std::array::from_fn(|i| a[i].minus(b[i]))))
                        .fold(UpperBound::ZERO, UpperBound::larger);
                    let difference = (gaps[k].value() - general.value()).abs();
                    assert!(
                        difference <= 1e-8 * (1.0 + sizes[k]),
                        "{n} {part:?} {k}: {gaps:?} {general:?}"
                    );
                }
            }
            p.compare_polynomial_controls_over::<1>(&q, (-1.0, 2.5), |_, both| {
                assert_eq!(both.radii[0], UpperBound::ZERO);
                for (c, point) in both.points[0].iter().zip(p.hull()) {
                    assert_eq!(*c, point.coordinates());
                }
            });
        }
    }

    /// Two tangents point the same way where the products of all their coefficients are proven positive: not where one
    /// pair is perpendicular, though the tangents agree at every common parameter.
    #[test]
    fn tangents_point_the_same_way_where_every_product_is_proven() {
        let line = |d: Vec3| Segment::polynomial(0.0, 1.0, &[Vec3::ZERO, d]);
        // The tangent turns from x to y: its two coefficients are perpendicular to each other.
        let turning = Segment::polynomial(0.0, 1.0, &[Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y]);
        let tangents = |p: &Segment<Vec3>, q: &Segment<Vec3>, part: (f64, f64)| {
            let mut same = false;
            p.compare_polynomial_controls_over::<2>(q, part, |k, both| {
                if k == 1 {
                    same = both.point_the_same_way();
                }
            });
            same
        };
        assert!(tangents(&line(Vec3::X), &line(Vec3::X + Vec3::Y), (0.0, 1.0)));
        assert!(!tangents(&line(Vec3::X), &line(Vec3::Y), (0.0, 1.0)));
        assert!(!tangents(&line(Vec3::X), &line(-Vec3::X), (0.0, 1.0)));
        assert!(!tangents(&turning, &turning, (0.0, 1.0)));
        assert!(tangents(&turning, &turning, (0.0, 0.5)));
        // A product no larger than its rounding proves nothing.
        assert!(!tangents(&line(Vec3::X), &line(Vec3::Y + Vec3::X * 1e-17), (0.0, 1.0)));
    }

    #[test]
    fn a_subdivided_segment_is_the_same_curve() {
        let s = cubic();
        let part = s.subdivided(0.5, 1.5);
        for k in 0..=10 {
            let t = 0.5 + k as f64 * 0.1;
            assert!((eval(&part, t) - eval(&s, t)).length() < 1e-14);
        }
        assert!(part.hull().all(|p| (0.0..=4.0).contains(&p.x)));
    }

    /// The patch at (u, v): its columns at u, then the segment in v through them, projected.
    fn eval_patch(p: &Patch, u: f64, v: f64) -> Vec3 {
        let mut s = Segment::empty(p.degree_v, p.region.min.y, p.region.max.y, p.rational);
        for j in 0..=p.degree_v {
            let c = p.column(j);
            let x = (u - c.t0) / (c.t1 - c.t0);
            s.points[j] = bernstein_value_and_slope(&c.points[..=c.degree], x).0;
            s.weights[j] = bernstein_value_and_slope(&c.weights[..=c.degree], x).0;
        }
        eval(&s, v)
    }

    #[test]
    fn a_patch_subdivided_in_both_directions_is_the_same_surface_over_the_part() {
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0));
        let mut p = Patch::new(2, 1, region, false);
        for i in 0..=2 {
            for j in 0..=1 {
                let k = p.index(i, j);
                p.points[k] = Vec3::new(i as f64, (i * j) as f64 + 0.5 * j as f64, (i + 3 * j) as f64 * 0.7);
                p.weights[k] = 1.0;
            }
        }
        let part = Box2::new(Vec2::new(0.25, 0.5), Vec2::new(0.75, 0.6));
        let q = p.subdivided(part);
        assert_eq!(q.region, part);
        for (u, v) in [(0.25, 0.5), (0.5, 0.55), (0.75, 0.6), (0.3, 0.58)] {
            assert!(
                (eval_patch(&q, u, v) - eval_patch(&p, u, v)).length() < 1e-14,
                "at ({u}, {v})"
            );
        }
        // The hull lies near the part in v too: a thin band in v has a thin box.
        let (lo, hi) = (eval_patch(&p, 0.25, 0.5), eval_patch(&p, 0.75, 0.6));
        let b = Box3::from_points(q.hull());
        assert!(b.max.z - b.min.z <= (hi.z - lo.z).abs() + 1e-12, "{b:?}");
    }

    #[test]
    fn a_patch_cut_into_a_used_buffer_is_the_subdivided_patch() {
        // A rational patch of degree 2 × 1 cut into a buffer that held a patch of higher degree: the places in use are
        // those of the general case, the patch subdivided anew.
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0));
        let mut p = Patch::new(2, 1, region, true);
        for i in 0..=2 {
            for j in 0..=1 {
                let k = p.index(i, j);
                p.points[k] = Vec3::new(i as f64, (i * j) as f64 + 0.5 * j as f64, (i + 3 * j) as f64 * 0.7);
                p.weights[k] = 1.0 + 0.25 * (i + j) as f64;
            }
        }
        let mut out = Patch::new(3, 3, Box2::new(Vec2::new(5.0, 5.0), Vec2::new(6.0, 6.0)), false);
        out.points.fill(Vec3::new(9.0, 9.0, 9.0));
        let part = Box2::new(Vec2::new(0.25, 0.5), Vec2::new(0.75, 0.6));
        p.cut_into(part, &mut out);
        let fresh = p.subdivided(part);
        assert_eq!(
            (out.degree_u, out.degree_v, out.rational, out.region),
            (2, 1, true, part)
        );
        for i in 0..=2 {
            for j in 0..=1 {
                let k = fresh.index(i, j);
                assert_eq!(
                    (out.points[k], out.weights[k]),
                    (fresh.points[k], fresh.weights[k]),
                    "({i}, {j})"
                );
            }
        }
        for (u, v) in [(0.25, 0.5), (0.5, 0.55), (0.75, 0.6)] {
            assert!(
                (eval_patch(&out, u, v) - eval_patch(&p, u, v)).length() < 1e-14,
                "at ({u}, {v})"
            );
        }
    }

    #[test]
    fn a_piece_that_is_not_rational_keeps_unit_weights_when_cut() {
        // Weights of 1 stay 1 through de Casteljau, also those of a piece cut beyond its range and those written into
        // a buffer that held a rational patch: cutting does not read them.
        let part = Box2::new(Vec2::new(0.1, 0.3), Vec2::new(0.9, 1.7));
        let mut out = sample_rational_patch();
        sample_patch(false).cut_into(part, &mut out);
        assert!(!out.rational);
        assert!(out.weights[..6].iter().all(|&w| w == 1.0), "{:?}", &out.weights[..6]);
        let segment = cubic().subdivided(0.3, 2.9);
        assert!(segment.weights.iter().all(|&w| w == 1.0));
        // The general case, de Casteljau on the unit weights, gives the same.
        let mut weights = [1.0; 4];
        cut_coefficients(&mut [0.0; 4], &mut weights, 1, (0.0, 2.0), (0.3, 1.9));
        assert_eq!(weights, [1.0; 4]);
    }

    #[test]
    fn a_rational_quarter_circle_keeps_its_points_when_subdivided() {
        let r = std::f64::consts::FRAC_1_SQRT_2;
        let mut s = Segment::polynomial(0.0, 1.0, &[Vec2::new(1.0, 0.0), Vec2::new(r, r), Vec2::new(0.0, 1.0)]);
        s.rational = true;
        s.weights[1] = r;
        let part = s.subdivided(0.25, 0.8);
        for k in 0..=10 {
            let t = 0.25 + k as f64 * 0.055;
            let p = eval(&part, t);
            assert!((p.length() - 1.0).abs() < 1e-14, "on the circle at {t}");
            assert!((p - eval(&s, t)).length() < 1e-14);
        }
        // The derivative of a circle never vanishes: its numerator lies in a cone below π/2 over a quarter.
        let (d, n) = s.derivative_coefficients();
        assert_eq!(n, 4);
        assert!(coefficient_cone(d[..n].iter().copied()).is_some());
    }

    #[test]
    fn the_derivative_coefficients_bound_the_derivative() {
        let s = cubic();
        let (d, n) = s.derivative_coefficients();
        let (axis, half) = coefficient_cone(d[..n].iter().copied()).expect("a regular piece");
        let h = 1e-6;
        for k in 0..=10 {
            let t = k as f64 * 0.2;
            let tangent = eval(&s, (t + h).min(2.0)) - eval(&s, (t - h).max(0.0));
            let angle = InnerProductSpace::angle(axis, tangent);
            assert!(angle <= half + 1e-6, "{angle} > {half} at {t}");
        }
        // A cusp has no cone.
        let cusp = Segment::polynomial(
            0.0,
            1.0,
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(1.0, 1.0),
                Vec2::new(0.0, 1.0),
                Vec2::new(1.0, 0.0),
            ],
        );
        let (d, n) = cusp.derivative_coefficients();
        assert_eq!(coefficient_cone(d[..n].iter().copied()), None);
    }

    #[test]
    fn the_hodograph_is_the_derivative_and_its_bound_bounds_the_second_derivative() {
        let s = cubic();
        let d = s.hodograph();
        assert_eq!((d.degree, d.t0, d.t1), (2, 0.0, 2.0));
        let h = 1e-6;
        let bend = d.derivative_bound(|p: Vec2| p.length());
        for k in 1..10 {
            let t = k as f64 * 0.2;
            let central = (eval(&s, t + h) - eval(&s, t - h)) * (1.0 / (2.0 * h));
            assert!((eval(&d, t) - central).length() < 1e-6, "the derivative at {t}");
            let (value, derivative) = s.value_and_derivative(t);
            assert!((value - eval(&s, t)).length() < 1e-14, "the point at {t}");
            assert!(
                (derivative - eval(&d, t)).length() < 1e-12,
                "the derivative by de Casteljau at {t}"
            );
            let second = (eval(&s, t + h) - eval(&s, t) * 2.0 + eval(&s, t - h)) * (1.0 / (h * h));
            assert!(
                second.length() <= bend * (1.0 + 1e-3),
                "{second:?} beyond {bend} at {t}"
            );
        }
        // A constant piece has the zero derivative.
        let point = Segment::polynomial(0.0, 1.0, &[Vec2::new(2.0, 3.0)]).hodograph();
        assert_eq!((point.degree, eval(&point, 0.5)), (0, Vec2::ZERO));
    }

    /// The coefficients of a polynomial of `degrees` in their order, coefficient (i, j) as `of` gives it.
    fn net(degrees: (usize, usize), of: impl Fn(usize, usize) -> Vec3) -> Vec<Vec3> {
        (0..=degrees.0)
            .flat_map(|i| (0..=degrees.1).map(move |j| (i, j)))
            .map(|(i, j)| of(i, j))
            .collect()
    }

    #[test]
    fn a_cone_holds_more_coefficients_than_lie_on_the_stack() {
        // The same directions once and many times over: the same cone within the accuracy of a measurement.
        let few = [Vec3::X, Vec3::new(1.0, 0.4, 0.0), Vec3::ZERO, Vec3::new(2.0, 0.0, -0.6)];
        let repeats = CONE_PLACES / few.len() + 1;
        let (axis, half) = coefficient_cone(few.into_iter()).expect("within a right angle");
        let many = (0..repeats).flat_map(|_| few);
        let (same_axis, same_half) = coefficient_cone(many).expect("within a right angle");
        assert!((axis - same_axis).length() < 1e-12, "{axis:?} against {same_axis:?}");
        assert!((half - same_half).abs() < 1e-12, "{half} against {same_half}");
    }

    #[test]
    fn a_cross_product_is_the_sum_over_the_pairs_bit_for_bit() {
        // Rows of every kind, up to the highest degree a patch has on one side.
        for (f, g) in [
            ((0, 0), (0, 0)),
            ((2, 3), (3, 2)),
            ((1, 4), (2, 3)),
            ((0, 5), (1, 6)),
            ((4, 5), (5, 4)),
            ((3, MAX_PATCH_DEGREE), (2, 7)),
            ((2, 7), (3, MAX_PATCH_DEGREE)),
            (
                (MAX_NURBS_DEGREE, MAX_NURBS_DEGREE),
                (MAX_NURBS_DEGREE, MAX_NURBS_DEGREE),
            ),
            ((MAX_PATCH_DEGREE, 3), (3, MAX_PATCH_DEGREE)),
        ] {
            let value = |i: usize, j: usize, k: usize| pm_numerics::sin((17 * i + 5 * j + 3 * k) as f64) - 0.25;
            let of = |shift: usize| {
                move |i: usize, j: usize| Vec3::new(value(i, j, shift), value(j, i, shift + 1), value(i, j, shift + 2))
            };
            let (a, b) = (net(f, of(0)), net(g, of(7)));
            let (nu, nv) = (f.0 + g.0, f.1 + g.1);
            let mut pairs = vec![Vec3::ZERO; (nu + 1) * (nv + 1)];
            for i1 in 0..=f.0 {
                for i2 in 0..=g.0 {
                    let fu = binomial(f.0, i1) * binomial(g.0, i2) / binomial(nu, i1 + i2);
                    for j1 in 0..=f.1 {
                        for j2 in 0..=g.1 {
                            let fv = binomial(f.1, j1) * binomial(g.1, j2) / binomial(nv, j1 + j2);
                            let k = (i1 + i2) * (nv + 1) + j1 + j2;
                            let product = a[i1 * (f.1 + 1) + j1].cross(b[i2 * (g.1 + 1) + j2]);
                            pairs[k] = pairs[k] + product * (fu * fv);
                        }
                    }
                }
            }
            let mut product = vec![Vec3::ZERO; pairs.len()];
            add_cross_product(&mut product, VectorNet::new(f, &a), VectorNet::new(g, &b));
            let bits =
                |v: &Vec<Vec3>| -> Vec<[u64; 3]> { v.iter().map(|p| [p.x, p.y, p.z].map(f64::to_bits)).collect() };
            assert_eq!(bits(&product), bits(&pairs), "{f:?} × {g:?}");
        }
    }

    #[test]
    fn the_cone_of_a_product_is_the_cone_of_the_general_numerator() {
        // The numerator of a polynomial patch is the product of the differences along u and v.
        let p = sample_patch(false);
        let (a, b) = (p.degree_u, p.degree_v);
        let du = net((a - 1, b), |i, j| p.points[p.index(i + 1, j)] - p.points[p.index(i, j)]);
        let dv = net((a, b - 1), |i, j| p.points[p.index(i, j + 1)] - p.points[p.index(i, j)]);
        let cone = cross_product_cone(VectorNet::new((a - 1, b), &du), VectorNet::new((a, b - 1), &dv), 0.0);
        assert_eq!(cone, p.normal_coefficients([false; 4]).cone());
    }

    #[test]
    fn the_half_angle_of_a_cone_is_the_largest_angle_of_every_coefficient() {
        // The special case against the general one: the angle of the coefficients near the least cosine against the
        // angle of every coefficient, also for coefficients nearly along the axis and of equal angles.
        let sets: [Vec<Vec3>; 4] = [
            (0..40)
                .map(|k| {
                    let t = f64::from(k) * 0.37;
                    let (s, c) = pm_numerics::sin_cos(t);
                    Vec3::new(c * 0.3, s * 0.2, 1.0) * (1.0 + f64::from(k % 7))
                })
                .collect(),
            vec![
                Vec3::new(1e-9, 0.0, 1.0),
                Vec3::new(0.0, 2e-9, 3.0),
                Vec3::new(-1e-9, -1e-9, 0.5),
            ],
            vec![
                Vec3::new(1.0, 0.0, 1.0),
                Vec3::new(-1.0, 0.0, 1.0),
                Vec3::new(0.0, 1.0, 1.0),
                Vec3::ZERO,
            ],
            vec![Vec3::new(0.0, 0.0, 1.0); 5],
        ];
        for set in &sets {
            let (axis, half) = coefficient_cone(set.iter().copied()).expect("within a right angle");
            let every = set.iter().map(|&c| axis.angle(c)).fold(0.0, f64::max) + ANGULAR_RESOLUTION;
            assert_eq!(half, every, "{set:?}");
        }
    }

    #[test]
    fn the_rounding_of_coefficients_grows_their_cone() {
        let (near, far) = (Vec3::new(0.0, 0.0, 2.0), Vec3::new(0.0, 1.0, 1.0) * 3.0);
        let coefficients = [near, far];
        let (axis, half) = coefficient_cone(coefficients.iter().copied()).expect("within a right angle");
        assert_eq!(
            coefficient_cone_within(coefficients.iter().copied(), 0.0),
            Some((axis, half)),
            "exact coefficients keep their cone"
        );
        // The turn of a sum of length at least the shortest coefficient times the cosine of the half angle.
        let noise = 1e-3;
        let (same, grown) = coefficient_cone_within(coefficients.iter().copied(), noise).expect("small");
        assert_eq!(same, axis);
        assert!((grown - half - noise / (cos(half) * 2.0)).abs() < 1e-15);
        // A rounding as long as the coefficients leaves nothing to say.
        assert_eq!(coefficient_cone_within(coefficients.iter().copied(), 10.0), None);
    }

    #[test]
    fn a_cone_within_the_angular_resolution_of_a_right_angle_is_empty() {
        // Coefficients at π/2 − θ to the axis (0, 1) on both sides of it, the cone grown by the angular resolution.
        let cone = |theta: f64| {
            coefficient_cone([Vec2::new(1.0, theta), Vec2::new(-1.0, theta), Vec2::new(0.0, 1.0)].into_iter())
        };
        let (axis, half) = cone(3.0 * ANGULAR_RESOLUTION).expect("a cone below π/2 by more than the resolution");
        assert_eq!(axis, Vec2::new(0.0, 1.0));
        assert!((half - (FRAC_PI_2 - 2.0 * ANGULAR_RESOLUTION)).abs() < 1e-14, "{half}");
        assert_eq!(cone(1.5 * ANGULAR_RESOLUTION), None, "within the resolution of π/2");
        assert_eq!(cone(0.0), None, "at π/2");
    }

    /// The largest |C′| sampled by central differences of the projected piece over [t0, t1], inside its range.
    fn sampled_speed<P: VectorSpace>(s: &Segment<P>, norm: impl Fn(P) -> f64) -> f64 {
        let h = 1e-6 * (s.t1 - s.t0);
        (0..=64)
            .map(|k| s.t0 + h + (s.t1 - s.t0 - 2.0 * h) * k as f64 / 64.0)
            .map(|t| norm((eval(s, t + h) - eval(s, t - h)) * (0.5 / h)))
            .fold(0.0, f64::max)
    }

    #[test]
    fn the_speed_bound_of_a_polynomial_piece_is_the_hull_of_its_hodograph() {
        // The differences (1, 2), (2, 0), (1, −2), times degree / width = 3 / 2.
        let s = cubic();
        let bound = s.derivative_bound(Vec2::length);
        assert_eq!(bound, 1.5 * Vec2::new(1.0, 2.0).length());
        assert!(bound >= sampled_speed(&s, Vec2::length));
        assert_eq!(s.derivative_bound(|p| p.x.abs()), 1.5 * 2.0);
        assert_eq!(s.derivative_bound(|p| p.y.abs()), 1.5 * 2.0);
        // The rational form with unit weights is the special case of no weight changing: the same values within the
        // accuracy of a measurement.
        let mut rational = s;
        rational.rational = true;
        let unit = rational.derivative_bound(Vec2::length);
        assert!(crate::test_support::same_value(unit, bound), "{unit} against {bound}");
    }

    #[test]
    fn the_speed_bound_of_a_rational_quarter_circle_holds_its_speed() {
        let r = std::f64::consts::FRAC_1_SQRT_2;
        let mut s = Segment::polynomial(0.0, 1.0, &[Vec2::new(1.0, 0.0), Vec2::new(r, r), Vec2::new(0.0, 1.0)]);
        s.rational = true;
        s.weights[1] = r;
        for part in [s, s.subdivided(0.2, 0.3), s.subdivided(0.6, 1.0)] {
            let bound = part.derivative_bound(Vec2::length);
            let sampled = sampled_speed(&part, Vec2::length);
            // The speed of this circle varies between √2 at the ends and about 1.66 in the middle; the weights vary
            // by at most a factor √2, and the bound pays that once in the smallest weight and once in their change.
            assert!(bound >= sampled * (1.0 - 1e-6), "{bound} below {sampled}");
            assert!(bound <= 4.0 * sampled, "{bound} above four times {sampled}");
        }
    }

    #[test]
    fn a_constant_piece_has_no_speed_and_a_piece_without_width_no_bound() {
        assert_eq!(
            Segment::polynomial(0.0, 1.0, &[Vec2::new(3.0, 4.0)]).derivative_bound(Vec2::length),
            0.0
        );
        let point = cubic().subdivided(0.5, 0.5);
        assert_eq!(point.derivative_bound(Vec2::length), f64::INFINITY);
    }

    /// The bilinear-quadratic patch of the subdivision test, over its region.
    fn sample_patch(rational: bool) -> Patch {
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0));
        let mut p = Patch::new(2, 1, region, rational);
        for i in 0..=2 {
            for j in 0..=1 {
                let k = p.index(i, j);
                p.points[k] = Vec3::new(i as f64, (i * j) as f64 + 0.5 * j as f64, (i + 3 * j) as f64 * 0.7);
            }
        }
        p
    }

    #[test]
    fn the_projected_control_hull_contains_the_patch() {
        for rational in [false, true] {
            let patch = sample_patch(rational);
            for axis in [Vec3::X, Vec3::new(2.0, -1.0, 0.5), Vec3::ZERO] {
                let range = patch.extent_along(axis);
                for u in [0.0, 0.5, 1.0] {
                    for v in [0.0, 1.0, 2.0] {
                        assert!(range.distance_to(axis.dot(eval_patch(&patch, u, v))) < 1e-14);
                    }
                }
            }
        }
    }

    #[test]
    fn the_derivative_bounds_of_a_patch_hold_its_partial_derivatives() {
        let p = sample_patch(false);
        let bounds = p.derivative_bounds();
        let h = 1e-6;
        let mut sampled = Vec2::ZERO;
        for k in 1..16 {
            for l in 1..16 {
                let (u, v) = (k as f64 / 16.0, 2.0 * l as f64 / 16.0);
                let su = (eval_patch(&p, u + h, v) - eval_patch(&p, u - h, v)) * (0.5 / h);
                let sv = (eval_patch(&p, u, v + h) - eval_patch(&p, u, v - h)) * (0.5 / h);
                sampled = Vec2::new(sampled.x.max(su.length()), sampled.y.max(sv.length()));
            }
        }
        assert!(
            bounds.x >= sampled.x && bounds.y >= sampled.y,
            "{bounds:?} against {sampled:?}"
        );
        assert!(
            bounds.x <= 4.0 * sampled.x && bounds.y <= 4.0 * sampled.y,
            "{bounds:?} against {sampled:?}"
        );
        // With unit weights the rational form gives the same values within the accuracy of a measurement; a part
        // without width in v bounds nothing across.
        let unit = sample_patch(true).derivative_bounds();
        assert!(
            crate::test_support::same_vector2(unit, bounds),
            "{unit:?} against {bounds:?}"
        );
        let line = p.subdivided(Box2::new(Vec2::new(0.25, 1.0), Vec2::new(0.75, 1.0)));
        let across = line.derivative_bounds();
        assert!(across.x.is_finite() && across.y == f64::INFINITY, "{across:?}");
    }

    #[test]
    fn the_size_of_a_numerator_is_the_length_of_its_largest_coefficient() {
        for p in [sample_patch(false), sample_rational_patch()] {
            let numerator = p.normal_coefficients([false; 4]);
            let size = numerator.size();
            assert!(numerator.coefficients().all(|c| c.length() <= size));
            assert!(numerator.coefficients().any(|c| c.length() == size));
        }
    }

    #[test]
    fn the_numerator_cut_to_a_part_is_that_of_the_part_over_its_width_and_holds_the_normals_of_a_line() {
        for p in [sample_patch(false), sample_rational_patch()] {
            let whole = p.normal_coefficients([false; 4]);
            // Over a part of a width, the numerator of the part laid over [0, 1]² is this one times the width of the
            // part relative to that of the region, in u and in v (here a half of 1 and a half of 2).
            let part = Box2::new(Vec2::new(0.25, 0.5), Vec2::new(0.75, 1.5));
            let (relative, size) = (0.5 * 0.5, whole.size());
            let (cut, of_part) = (
                whole.cut(p.region, part),
                p.subdivided(part).normal_coefficients([false; 4]),
            );
            assert_eq!(cut.degrees(), whole.degrees());
            for i in 0..=cut.degrees().0 {
                for j in 0..=cut.degrees().1 {
                    let d = (cut.at(i, j) * relative - of_part.at(i, j)).length();
                    assert!(d <= 1e-12 * size, "coefficient ({i}, {j}): {d} of {size}");
                }
            }
            // Over a line there is no width to scale by: the cone holds the normals along it.
            let line = Box2::new(Vec2::new(0.4, 0.5), Vec2::new(0.4, 1.5));
            let cone = whole.cut(p.region, line).cone();
            assert!(!cone.is_all(), "a line has a cone");
            let h = 1e-6;
            for v in [0.5, 0.8, 1.1, 1.5] {
                let su = (eval_patch(&p, 0.4 + h, v) - eval_patch(&p, 0.4 - h, v)) * (0.5 / h);
                let sv = (eval_patch(&p, 0.4, v + h) - eval_patch(&p, 0.4, v - h)) * (0.5 / h);
                let normal = su.cross(sv).normalized().expect("a regular patch");
                // The normal is that of differences, good to a millionth.
                assert!(
                    cone.axis().angle(normal) <= cone.half_angle() + 1e-6,
                    "the normal at v = {v}: {} against {}",
                    cone.axis().angle(normal),
                    cone.half_angle()
                );
            }
        }
    }

    /// A rational patch of degree (4, 5) with weights from 0.75 to 2.75, over [0, 1] × [0, 2].
    fn sample_rational_patch() -> Patch {
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0));
        let mut p = Patch::new(4, 5, region, true);
        for i in 0..=4 {
            for j in 0..=5 {
                let k = p.index(i, j);
                let w = 0.75 + 0.25 * ((2 * i + 3 * j) % 9) as f64;
                let x = Vec3::new(i as f64, j as f64 * 0.8, ((i * j) % 3) as f64 * 0.7);
                (p.points[k], p.weights[k]) = (x * w, w);
            }
        }
        p
    }

    #[test]
    fn the_bounds_of_the_higher_derivatives_of_a_rational_patch_hold_its_fourth_derivatives() {
        let p = sample_rational_patch();
        let HigherDerivativeBounds { third, fourth } = p.higher_derivative_bounds(true);
        assert!(third.iter().all(|b| b.is_finite()));
        for k in 0..=8 {
            for l in 0..=8 {
                let (u, v) = (k as f64 / 8.0, 2.0 * l as f64 / 8.0);
                for (i, (d, bound)) in p.fourth_derivatives_at(u, v).iter().zip(fourth).enumerate() {
                    assert!(
                        d.length() <= bound.value(),
                        "entry {i} at ({u}, {v}): {} against {}",
                        d.length(),
                        bound.value()
                    );
                }
            }
        }
    }

    /// A rational patch of degree (5, 2) over [0, 1] × [−1, 1], `length` long and one wide, with the weights 1,
    /// `middle`, 1 in every row, and with an S-shaped path along u.
    fn long_patch(length: f64, middle: f64) -> Patch {
        let mut p = Patch::new(5, 2, Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 1.0)), true);
        p.weights_only_across = true;
        for i in 0..=5 {
            for (j, w) in [1.0, middle, 1.0].into_iter().enumerate() {
                let k = p.index(i, j);
                let along = i as f64 / 5.0;
                let x = Vec3::new(
                    length * along,
                    j as f64 / 2.0,
                    0.1 * f64::from(j == 1) + 0.3 * along * along,
                );
                (p.points[k], p.weights[k]) = (x * w, w);
            }
        }
        p
    }

    #[test]
    fn the_bounds_by_rows_hold_the_derivatives_and_do_not_grow_with_the_length_of_the_patch() {
        for middle in [0.11, 0.25, 1.0, 4.0, 9.0] {
            let p = long_patch(100.0, middle);
            let part = Box2::new(Vec2::new(0.3, -0.2), Vec2::new(0.6, 0.1));
            for p in [p, p.subdivided(part)] {
                let general = Patch {
                    weights_only_across: false,
                    ..p
                };
                let r = p.region();
                let (rows, whole) = (p.higher_derivative_bounds(true), general.higher_derivative_bounds(true));
                // Across the patch, where the length counts in the general bound alone.
                assert!(
                    rows.third[0].value() <= whole.third[0].value() * (1.0 + 1e-9),
                    "{middle}"
                );
                assert!(
                    rows.fourth[0].value() <= whole.fourth[0].value() * (1.0 + 1e-9),
                    "{middle}"
                );
                for k in 0..=8 {
                    for l in 0..=8 {
                        let u = r.min.x + (r.max.x - r.min.x) * k as f64 / 8.0;
                        let v = r.min.y + (r.max.y - r.min.y) * l as f64 / 8.0;
                        for (i, (d, bound)) in p.fourth_derivatives_at(u, v).iter().zip(rows.fourth).enumerate() {
                            // The derivative at a point is rounded, by its size and that of the points.
                            let slack = 1e-9 * (d.length() + 100.0);
                            assert!(
                                d.length() <= bound.value() + slack,
                                "{middle}, entry {i} at ({u}, {v}): {} against {}",
                                d.length(),
                                bound.value()
                            );
                        }
                    }
                }
            }
            // A straight path along the patch adds the same to every point of a row, and nothing across it.
            let across = |length: f64| {
                let bounds = long_patch(length, middle).higher_derivative_bounds(true);
                [bounds.third[0].value(), bounds.fourth[0].value()]
            };
            for (long, short) in across(100.0).into_iter().zip(across(1.0)) {
                assert!(
                    (long - short).abs() <= 1e-9 * (1.0 + short),
                    "{middle}: {long} against {short}"
                );
            }
        }
    }

    #[test]
    fn the_third_derivative_bounds_of_a_patch_are_the_same_with_and_without_the_fourth() {
        // Not asked, the fourth are no statement; the third do not depend on it, rational or not.
        for p in [sample_patch(false), sample_patch(true), sample_rational_patch()] {
            let (with, without) = (p.higher_derivative_bounds(true), p.higher_derivative_bounds(false));
            assert_eq!(without.third, with.third);
            assert_eq!(without.fourth, [UpperBound::INFINITY; FOURTH_DERIVATIVES]);
            assert!(with.fourth.iter().all(|b| b.is_finite()));
        }
    }

    #[test]
    fn the_bound_of_the_derivative_of_the_weights_is_that_of_a_point_with_two_coordinates_zero() {
        // The weights alone (one coordinate) give what the general case with the weights as a point on an axis gives.
        let p = sample_rational_patch();
        let alone = p.coefficient_derivative_bounds(0..=NEXT_DERIVATIVE_ORDER, |k| [Range::point(p.weights[k])]);
        let padded = p.coefficient_derivative_bounds(0..=NEXT_DERIVATIVE_ORDER, |k| {
            [Range::point(p.weights[k]), Range::point(0.0), Range::point(0.0)]
        });
        assert_eq!(alone, padded);
    }

    /// The patch of [`sample_rational_patch`] with the projected points as a polynomial patch.
    fn sample_polynomial_patch() -> Patch {
        let mut p = sample_rational_patch();
        for k in 0..p.index(p.degree_u, p.degree_v) + 1 {
            p.points[k] = p.points[k] * (1.0 / p.weights[k]);
            p.weights[k] = 1.0;
        }
        p.rational = false;
        p
    }

    #[test]
    fn the_bounds_of_the_mixed_derivatives_are_those_of_the_differences_by_their_definition() {
        // Points of small integers: every difference is exact, so the table gives the largest length of the mixed
        // differences Σ (−1)^(i − a + j − b) C(i, a) C(j, b) P(k + a, l + b) times p!/(p − i)! · q!/(q − j)! / 2ʲ, the
        // widths of the region 1 and 2, up to the rounding of that factor and of the product.
        // Steps of the factor and the product rounded up: eight quotients and products, a step of 2⁻⁵² each, with room.
        const FACTOR_ROUNDING: f64 = 1e-14;
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0));
        let mut p = Patch::new(4, 3, region, false);
        for i in 0..=4 {
            for j in 0..=3 {
                let k = p.index(i, j);
                p.points[k] = Vec3::new((i * i * j) as f64, ((i + 2 * j) % 5) as f64, (i * j * j) as f64 - 3.0);
            }
        }
        let falling = |n: usize, k: usize| ((n - k + 1)..=n).product::<usize>() as f64;
        let sign = |k: usize| if k.is_multiple_of(2) { 1.0 } else { -1.0 };
        let bounds = p.coefficient_derivative_bounds(0..=NEXT_DERIVATIVE_ORDER, |k| Range::coordinates_of(p.points[k]));
        for (i, row) in bounds.iter().enumerate() {
            for (j, &table) in row.iter().enumerate().take(NEXT_DERIVATIVE_ORDER - i + 1) {
                if i > p.degree_u || j > p.degree_v {
                    assert_eq!(table, UpperBound::ZERO, "({i}, {j}) above the degree");
                    continue;
                }
                let mut largest = UpperBound::ZERO;
                for k in 0..=p.degree_u - i {
                    for l in 0..=p.degree_v - j {
                        let mut d = Vec3::ZERO;
                        for a in 0..=i {
                            for b in 0..=j {
                                let c = sign(i - a + j - b) * binomial(i, a) * binomial(j, b);
                                d = d + p.points[p.index(k + a, l + b)] * c;
                            }
                        }
                        largest = largest.larger(UpperBound::length(d));
                    }
                }
                // The factor is rounded outward by a step per quotient and product; the differences not at all.
                let exact = largest.value() * falling(4, i) * falling(3, j) / f64::from(1 << j);
                let bound = table.value();
                assert!(
                    exact <= bound && bound <= exact * (1.0 + FACTOR_ROUNDING),
                    "({i}, {j}): {bound} against {exact}"
                );
            }
        }
        // One order alone is that order of all of them.
        let second = p.mixed_derivative_bounds(2);
        assert_eq!(
            second,
            [0, 1, 2, 3, 4].map(|i| if i <= 2 { bounds[i][2 - i].value() } else { 0.0 })
        );
    }

    #[test]
    fn the_bounds_of_the_higher_derivatives_of_a_polynomial_patch_hold_its_fourth_derivatives() {
        // Coordinates that are no small integers: the differences round, and the table holds them outward.
        let p = sample_polynomial_patch();
        let HigherDerivativeBounds { third, fourth } = p.higher_derivative_bounds(true);
        assert!(third.iter().all(|b| b.is_finite()));
        for k in 0..=8 {
            for l in 0..=8 {
                let (u, v) = (k as f64 / 8.0, 2.0 * l as f64 / 8.0);
                for (i, (d, bound)) in p.fourth_derivatives_at(u, v).iter().zip(fourth).enumerate() {
                    assert!(d.length() <= bound.value(), "entry {i} at ({u}, {v})");
                }
            }
        }
    }

    /// Coefficient k of the piece of the interval `span` by itself: the blossom at (a, …, a, b, …, b) with k times b,
    /// all levels of de Boor's scheme on all control points of the interval. The general case of
    /// [`Segment::extracted`], homogeneous point and weight.
    fn blossom_of_interval(knots: &KnotVector, span: usize, control: &[(Vec3, f64)], k: usize) -> (Vec3, f64) {
        let p = knots.degree();
        let s = span as isize;
        let (a, b) = (knots.knot(s), knots.knot(s + 1));
        let mut d = [Vec3::ZERO; MAX_NURBS_DEGREE + 1];
        let mut w = [1.0; MAX_NURBS_DEGREE + 1];
        for r in 0..=p {
            let i = (s - p as isize + r as isize).rem_euclid(control.len() as isize) as usize;
            (d[r], w[r]) = (control[i].0 * control[i].1, control[i].1);
        }
        for j in 1..=p {
            let x = if j <= p - k { a } else { b };
            for r in (j..=p).rev() {
                let lo = knots.knot(s - p as isize + r as isize);
                let hi = knots.knot(s + 1 + r as isize - j as isize);
                let alpha = (x - lo) / (hi - lo);
                d[r] = d[r - 1] * (1.0 - alpha) + d[r] * alpha;
                w[r] = w[r - 1] * (1.0 - alpha) + w[r] * alpha;
            }
        }
        (d[p], w[p])
    }

    #[test]
    fn the_extraction_of_an_interval_gives_the_blossom_of_every_coefficient() {
        let open = |degree: usize, inner: &[f64]| {
            let ends = |x: f64| std::iter::repeat_n(x, degree + 1);
            let knots = ends(0.0).chain(inner.iter().copied()).chain(ends(3.0)).collect();
            KnotVector::new(degree, knots, false).expect("valid knots")
        };
        let vectors = [
            open(1, &[]),
            open(2, &[]),
            open(3, &[0.3, 1.7, 2.0]),
            open(5, &[0.7, 0.7, 1.1, 2.9]),
            KnotVector::new(3, vec![0.0, 1.0, 2.5, 3.0, 4.2], true).expect("valid knots"),
        ];
        for knots in vectors {
            let (p, n) = (knots.degree(), knots.count());
            for rational in [false, true] {
                let control: Vec<(Vec3, f64)> = (0..n)
                    .map(|i| {
                        let t = i as f64;
                        let w = if rational { 1.0 + 0.3 * (i % 4) as f64 } else { 1.0 };
                        (Vec3::new(t * 0.1, 1.0 / (t + 3.0), t * t * 0.7), w)
                    })
                    .collect();
                let at = |i: isize| control[i.rem_euclid(n as isize) as usize];
                // Every knot interval of the range that has a width: from the degree on if open.
                let first = if knots.period().is_some() { 0 } else { p };
                for span in (first..n).filter(|&i| knots.knot(i as isize) < knots.knot(i as isize + 1)) {
                    let piece = Segment::extracted(&knots, span, |i| at(i).0 * at(i).1, |i| at(i).1, rational);
                    for k in 0..=p {
                        let (point, weight) = blossom_of_interval(&knots, span, &control, k);
                        assert_eq!(
                            (piece.points[k], piece.weights[k]),
                            (point, weight),
                            "degree {p}, interval {span}, coefficient {k}, rational {rational}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    #[should_panic(expected = "not rational")]
    fn a_rational_partial_is_not_the_difference_of_neighbouring_controls() {
        let _ = sample_patch(true).partial_coefficients(false).count();
    }

    #[test]
    fn signed_partial_ranges_enclose_both_directions_of_a_polynomial_patch() {
        let p = sample_patch(false);
        for along_u in [true, false] {
            let bounds = p.partial_ranges(along_u);
            for v in p.partial_coefficients(along_u) {
                for (value, bound) in [v.x, v.y, v.z].into_iter().zip(bounds) {
                    assert!(value >= bound.lo() && value <= bound.hi());
                }
            }
        }
        let line = Patch::new(0, 1, p.region(), false);
        assert_eq!(line.partial_ranges(true), [Range::point(0.0); 3]);
    }

    #[test]
    fn signed_partial_ranges_enclose_the_partials_of_a_rational_patch() {
        // The step of the central difference: its error, about the square, lies far below the slack asked for.
        const STEP: f64 = 1e-5;
        const SLACK: f64 = 1e-8;
        let mut p = sample_patch(true);
        for (k, weight) in [1.0, 0.25, 0.5, 2.0, 1.5, 0.7].into_iter().enumerate() {
            p.points[k] = p.points[k] * weight;
            p.weights[k] = weight;
        }
        for (along_u, step) in [(true, Vec2::X * STEP), (false, Vec2::Y * STEP)] {
            let bounds = p.partial_ranges(along_u);
            for (u, v) in [(0.1, 0.1), (0.5, 1.0), (0.9, 0.2), (0.2, 1.9), (0.9, 1.9)] {
                let [ahead, behind] = [1.0, -1.0].map(|side| eval_patch(&p, u + side * step.x, v + side * step.y));
                let slope = (ahead - behind) * (0.5 / STEP);
                for (value, bound) in [slope.x, slope.y, slope.z].into_iter().zip(bounds) {
                    assert!(
                        value > bound.lo() - SLACK && value < bound.hi() + SLACK,
                        "{value}, {bound:?}"
                    );
                }
            }
        }
        // Equal weights: the derivative of the polynomial patch, within the rounding.
        let [equal, own] = [true, false].map(|rational| sample_patch(rational).partial_ranges(false));
        for (a, b) in equal.into_iter().zip(own) {
            assert!(
                (a.lo() - b.lo()).abs() < 1e-12 && (a.hi() - b.hi()).abs() < 1e-12,
                "{a:?}, {b:?}"
            );
        }
    }

    #[test]
    fn the_partial_coefficients_of_a_patch_hold_its_partial_derivatives() {
        let p = sample_patch(false);
        let (along_u, along_v): (Vec<Vec3>, Vec<Vec3>) = (
            p.partial_coefficients(true).collect(),
            p.partial_coefficients(false).collect(),
        );
        // Degree 2 in u with 2 columns, degree 1 in v with 3 rows.
        assert_eq!((along_u.len(), along_v.len()), (4, 3));
        // The derivative is a convex combination of them: within their box, at the corners one of them.
        let hull = |c: &[Vec3]| Box3::from_points(c.iter().copied());
        for k in 0..=8 {
            for l in 0..=8 {
                let (u, v) = (k as f64 / 8.0, 2.0 * l as f64 / 8.0);
                let (_, su, sv) = p.derivatives_at(u, v);
                assert!(hull(&along_u).expanded(1e-12).contains(su), "{su:?} at ({u}, {v})");
                assert!(hull(&along_v).expanded(1e-12).contains(sv), "{sv:?} at ({u}, {v})");
            }
        }
        let (_, su, _) = p.derivatives_at(0.0, 0.0);
        assert!(su.dist(along_u[0]) < 1e-12, "{su:?} against {:?}", along_u[0]);
    }
}
