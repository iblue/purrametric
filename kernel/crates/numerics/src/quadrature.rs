//! Adaptive numerical integration over intervals, rectangles and triangles, of a number or of several numbers at once
//! ([`Integrand`]).
//!
//! Every rule estimates its own error; a piece whose estimate exceeds its share of the target (proportional to its
//! length or area) is subdivided. Pieces are processed depth first, left before right, and their results are summed
//! in that order, so that the sum is the same on every platform.
//!
//! Comparisons with operators: the error estimates of the cells against their shares of the target. They decide where
//! to refine, and the result carries the target it reached.

use pm_trace::{Counter, Trace};

use crate::boxes::Box2;
use crate::linalg::max_abs;
use crate::range::Range;
use crate::solve::SolveError;
use crate::vector::Vec2;

/// Most pieces (subintervals or cells) of one adaptive integration. Smooth integrands reach targets near the rounding
/// of `f64` in a few dozen pieces; a thousand allows kinks and nearly singular integrands while bounding the cost to
/// 15,000 evaluations on an interval and 225,000 on a rectangle or a triangle.
pub const QUADRATURE_MAX_INTERVALS: usize = 1000;

/// Nodes of the 15-point Gauss-Kronrod rule on [−1, 1], the non-negative half, largest first; the negative nodes are
/// their mirror images. The odd entries (index 1, 3, 5, 7) are the nodes of the embedded 7-point Gauss rule. Values
/// from the mathematics of the rule (as tabulated in QUADPACK), rounded to `f64`.
const KRONROD_NODES: [f64; 8] = [
    0.9914553711208126,
    0.9491079123427585,
    0.8648644233597691,
    0.7415311855993945,
    0.5860872354676911,
    0.4058451513773972,
    0.20778495500789848,
    0.0,
];

/// Weights of the 15-point Kronrod rule at [`KRONROD_NODES`].
const KRONROD_WEIGHTS: [f64; 8] = [
    0.022935322010529224,
    0.06309209262997856,
    0.10479001032225019,
    0.14065325971552592,
    0.1690047266392679,
    0.19035057806478542,
    0.20443294007529889,
    0.20948214108472782,
];

/// Weights of the 7-point Gauss rule at the odd entries of [`KRONROD_NODES`].
const GAUSS_WEIGHTS: [f64; 4] = [
    0.1294849661688697,
    0.27970539148927664,
    0.3818300505051189,
    0.4179591836734694,
];

/// Number of nodes of the Kronrod rule.
const KRONROD_POINTS: usize = 2 * KRONROD_NODES.len() - 1;

/// The highest degree of a polynomial the 15-point Kronrod rule integrates exactly ([`Quadrature::kronrod`]): 3n + 1
/// for the Kronrod extension of the n-point Gauss rule with n = 7 odd, from the mathematics of the rule.
pub const KRONROD_EXACT_DEGREE: usize = 3 * (KRONROD_NODES.len() - 1) + 1;

/// The Kronrod nodes on [−1, 1] in ascending order with the Kronrod weight and the Gauss weight (0 off the Gauss
/// nodes).
fn kronrod_rule() -> [(f64, f64, f64); KRONROD_POINTS] {
    let last = KRONROD_NODES.len() - 1;
    std::array::from_fn(|p| {
        let (k, sign) = if p <= last {
            (p, -1.0)
        } else {
            (KRONROD_POINTS - 1 - p, 1.0)
        };
        let gauss = if k % 2 == 1 { GAUSS_WEIGHTS[k / 2] } else { 0.0 };
        (sign * KRONROD_NODES[k], KRONROD_WEIGHTS[k], gauss)
    })
}

/// A value an adaptive quadrature integrates: a number, or a fixed array of numbers integrated together over the same
/// pieces, so that one subdivision and one evaluation per node serve all of them (e.g. the volume, the moments and the
/// products of inertia of a body). The error of a piece is that of its worst component, so every component meets the
/// target.
pub trait Integrand: Copy {
    /// The value 0.
    const ZERO: Self;

    /// The sum, component by component.
    fn plus(self, other: Self) -> Self;

    /// The value times `factor`, component by component.
    fn times(self, factor: f64) -> Self;

    /// The largest absolute value of a component; NaN if a component is NaN, so that a NaN error estimate never
    /// accepts a piece.
    fn magnitude(self) -> f64;
}

impl Integrand for f64 {
    const ZERO: f64 = 0.0;

    fn plus(self, other: f64) -> f64 {
        self + other
    }

    fn times(self, factor: f64) -> f64 {
        self * factor
    }

    fn magnitude(self) -> f64 {
        self.abs()
    }
}

impl<const N: usize> Integrand for [f64; N] {
    const ZERO: [f64; N] = [0.0; N];

    fn plus(self, other: [f64; N]) -> [f64; N] {
        std::array::from_fn(|i| self[i] + other[i])
    }

    fn times(self, factor: f64) -> [f64; N] {
        self.map(|x| x * factor)
    }

    fn magnitude(self) -> f64 {
        max_abs(&self)
    }
}

/// The difference a − b of two integrands.
fn minus<T: Integrand>(a: T, b: T) -> T {
    a.plus(b.times(-1.0))
}

/// Adaptive integration.
pub enum Quadrature {}

impl Quadrature {
    /// The integral of `f` over [a, b], adaptive with Gauss-Kronrod (7/15 points): a subinterval whose error estimate
    /// |K15 − G7| (of its worst component) is above its share of `target` is halved.
    ///
    /// # Preconditions
    /// a ≤ b, both finite; `target` > 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`QUADRATURE_MAX_INTERVALS`] subintervals would be needed.
    ///
    /// # Cost
    /// 15 evaluations of `f` per subinterval; a stack of pending subintervals.
    pub fn integrate<T: Integrand>(mut f: impl FnMut(f64) -> T, a: f64, b: f64, target: f64) -> Result<T, SolveError> {
        assert!(
            a <= b && a.is_finite() && b.is_finite(),
            "integration over a finite interval a <= b"
        );
        assert!(target > 0.0, "the target of an integration is positive, got {target}");
        let rule = kronrod_rule();
        let total = b - a;
        let mut sum = T::ZERO;
        let mut pieces = 0;
        let mut stack = vec![(a, b)];
        while let Some((lo, hi)) = stack.pop() {
            pieces = next_piece(pieces)?;
            let (half, mid) = ((hi - lo) * 0.5, lo + (hi - lo) * 0.5);
            let (mut kronrod, mut gauss) = (T::ZERO, T::ZERO);
            for &(x, wk, wg) in &rule {
                let v = f(mid + half * x);
                kronrod = kronrod.plus(v.times(wk));
                gauss = gauss.plus(v.times(wg));
            }
            let (kronrod, error) = (kronrod.times(half), minus(kronrod, gauss).times(half).magnitude());
            if total == 0.0 || error <= target * (hi - lo) / total {
                sum = sum.plus(kronrod);
            } else {
                stack.push((mid, hi));
                stack.push((lo, mid));
            }
        }
        Ok(sum)
    }

    /// The 15-point Kronrod rule over [a, b] once, without an estimate of its error and without subdivision: exact for
    /// a polynomial of degree up to [`KRONROD_EXACT_DEGREE`], up to rounding, e.g. ½ C × C′ over a span of a B-spline
    /// curve without weights, whose degree is 2p − 1 for the degree p of the curve.
    ///
    /// # Parameters
    /// - `f`: the integrand, called at the 15 nodes of the rule on [a, b].
    /// - `a`: the lower end of the interval.
    /// - `b`: the upper end.
    ///
    /// # Returns
    /// The integral of `f` over [a, b] by the rule; for a polynomial of at most [`KRONROD_EXACT_DEGREE`] its exact
    /// value up to rounding.
    ///
    /// # Preconditions
    /// a ≤ b, both finite.
    ///
    /// # Cost
    /// 15 evaluations of `f`, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Quadrature;
    ///
    /// // x⁹ over [0, 2]: 2¹⁰ / 10, exactly, as the degree 9 lies within the exactness of the rule.
    /// let integral = Quadrature::kronrod(|x: f64| x * x * x * x * x * x * x * x * x, 0.0, 2.0);
    /// assert!((integral - 102.4).abs() < 1e-12);
    /// ```
    pub fn kronrod<T: Integrand>(mut f: impl FnMut(f64) -> T, a: f64, b: f64) -> T {
        assert!(
            a <= b && a.is_finite() && b.is_finite(),
            "integration over a finite interval a <= b"
        );
        let (half, mid) = ((b - a) * 0.5, a + (b - a) * 0.5);
        let mut sum = T::ZERO;
        for &(x, wk, _) in &kronrod_rule() {
            sum = sum.plus(f(mid + half * x).times(wk));
        }
        sum.times(half)
    }

    /// The integral of `f` over a rectangle, with the tensor product of the Gauss-Kronrod rules: a cell whose error
    /// estimate (of its worst component) is above its share of `target` (by area) is split into four.
    ///
    /// # Preconditions
    /// `region` is non-empty and finite; `target` > 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`QUADRATURE_MAX_INTERVALS`] cells would be needed.
    ///
    /// # Cost
    /// 225 evaluations of `f` per cell.
    pub fn integrate_2d<T: Integrand>(
        mut f: impl FnMut(f64, f64) -> T,
        region: Box2,
        target: f64,
    ) -> Result<T, SolveError> {
        assert!(
            !region.is_empty() && region.is_finite(),
            "integration over a non-empty, finite rectangle"
        );
        assert!(target > 0.0, "the target of an integration is positive, got {target}");
        let rule = kronrod_rule();
        let total = region.area();
        let mut sum = T::ZERO;
        let mut pieces = 0;
        let mut stack = vec![region];
        while let Some(cell) = stack.pop() {
            pieces = next_piece(pieces)?;
            let half = (cell.max - cell.min) * 0.5;
            let mid = cell.center();
            let (mut kronrod, mut gauss) = (T::ZERO, T::ZERO);
            for &(x, wkx, wgx) in &rule {
                for &(y, wky, wgy) in &rule {
                    let v = f(mid.x + half.x * x, mid.y + half.y * y);
                    kronrod = kronrod.plus(v.times(wkx * wky));
                    gauss = gauss.plus(v.times(wgx * wgy));
                }
            }
            let jacobian = half.x * half.y;
            let (kronrod, error) = (
                kronrod.times(jacobian),
                minus(kronrod, gauss).times(jacobian).magnitude(),
            );
            if total == 0.0 || error <= target * cell.area() / total {
                sum = sum.plus(kronrod);
            } else {
                stack.extend(cell.quarters().into_iter().rev());
            }
        }
        Ok(sum)
    }

    /// The integral of `f` over the triangle a, b, c, with the sign of its orientation: negative if a, b, c run
    /// clockwise. The unit square is mapped onto the triangle (Duffy), (ξ, η) ↦ a + ξ (b − a) + ξ η (c − b), with
    /// Jacobian 2 · area · ξ (signed), and integrated with [`Quadrature::integrate_2d`]. The side ξ = 0 collapses into
    /// the corner a; the integrand stays smooth there, because the Jacobian vanishes with it. For example the mass
    /// properties over the triangulation of a face in its parameter space.
    ///
    /// Signed, so that the triangles of a triangulation sum to the integral over its region whatever their shape:
    /// every inner side is run once each way. A triangulation made in another plane and taken over by its corners (a
    /// face triangulated in a chart of its surface, whose sides are straight in the chart but not in the parameter
    /// plane) can have a thin triangle that runs the other way round there; its integral then cancels the overlap of
    /// its neighbours.
    ///
    /// # Preconditions
    /// The corners are finite; `target` > 0. A degenerate triangle has the integral 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`QUADRATURE_MAX_INTERVALS`] cells would be needed.
    ///
    /// # Cost
    /// 225 evaluations of `f` per cell of the square, as for [`Quadrature::integrate_2d`].
    pub fn integrate_triangle<T: Integrand>(
        mut f: impl FnMut(f64, f64) -> T,
        a: Vec2,
        b: Vec2,
        c: Vec2,
        target: f64,
    ) -> Result<T, SolveError> {
        assert!(
            [a, b, c].iter().all(|p| p.is_finite()),
            "integration over a finite triangle"
        );
        assert!(target > 0.0, "the target of an integration is positive, got {target}");
        let double_area = Vec2::double_area(a, b, c);
        if double_area == 0.0 {
            return Ok(T::ZERO);
        }
        let (ab, bc) = (b - a, c - b);
        let square = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        Quadrature::integrate_2d(
            |xi, eta| {
                let p = a + (ab + bc * eta) * xi;
                f(p.x, p.y).times(double_area * xi)
            },
            square,
            target,
        )
    }

    /// The integral of `f` over the triangle a, b, c, with the sign of its orientation, for an `f` that is smooth
    /// only within the cells of a grid: the triangle is cut by the lines x = `xs[i]` and y = `ys[j]` into its parts
    /// in the cells, each fanned into triangles and integrated with [`Quadrature::integrate_triangle`] with its share
    /// of `target` by area. E.g. the mass properties over a face on a fitted surface, whose derivatives jump at the
    /// knots: across a knot the rule converges slowly, within a cell in a few pieces.
    ///
    /// Lines that do not cross the interior of the triangle cut nothing; without such lines the result is that of
    /// [`Quadrature::integrate_triangle`], the same values.
    ///
    /// # Preconditions
    /// The corners are finite; `xs` and `ys` ascend; `target` > 0. A degenerate triangle has the integral 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if a part needs more than [`QUADRATURE_MAX_INTERVALS`] cells.
    ///
    /// # Cost
    /// As for [`Quadrature::integrate_triangle`] per part; a part per cell the triangle meets, and per triangle the
    /// polygons of its parts.
    pub fn integrate_triangle_in_cells<T: Integrand>(
        mut f: impl FnMut(f64, f64) -> T,
        a: Vec2,
        b: Vec2,
        c: Vec2,
        xs: &[f64],
        ys: &[f64],
        target: f64,
    ) -> Result<T, SolveError> {
        assert!(
            xs.is_sorted() && ys.is_sorted(),
            "the lines of the cells of an integration ascend"
        );
        let double_area = Vec2::double_area(a, b, c);
        if double_area == 0.0 {
            return Quadrature::integrate_triangle(f, a, b, c, target);
        }
        let mut sum = T::ZERO;
        for strip in cut_at(vec![a, b, c], xs, |p| p.x) {
            for part in cut_at(strip, ys, |p| p.y) {
                for k in 1..part.len() - 1 {
                    let (p, q, r) = (part[0], part[k], part[k + 1]);
                    let share = target * (Vec2::double_area(p, q, r) / double_area).abs();
                    if share > 0.0 {
                        sum = sum.plus(Quadrature::integrate_triangle(&mut f, p, q, r, share)?);
                    }
                }
            }
        }
        Ok(sum)
    }
}

/// The parts of the convex polygon `polygon` between the lines `coordinate(p) = k` for the ascending `lines`, in the
/// order of the lines, each convex and in the orientation of the polygon; a line that does not cross the interior cuts
/// nothing. E.g. a triangle cut into its parts in the strips between the knots of a spline.
fn cut_at(polygon: Vec<Vec2>, lines: &[f64], coordinate: impl Fn(Vec2) -> f64) -> Vec<Vec<Vec2>> {
    let mut parts = Vec::new();
    let mut rest = polygon;
    for &k in lines {
        let (lo, hi) = Range::hull(rest.iter().map(|&p| coordinate(p)))
            .expect("every part keeps a corner of the polygon, or a crossing")
            .ends();
        if k <= lo || k >= hi {
            continue;
        }
        let mut below = Vec::with_capacity(rest.len() + 1);
        let mut above = Vec::with_capacity(rest.len() + 1);
        for (i, &p) in rest.iter().enumerate() {
            let q = rest[(i + 1) % rest.len()];
            let (cp, cq) = (coordinate(p), coordinate(q));
            if cp <= k {
                below.push(p);
            }
            if cp >= k {
                above.push(p);
            }
            if (cp < k && cq > k) || (cp > k && cq < k) {
                let crossing = p + (q - p) * ((k - cp) / (cq - cp));
                below.push(crossing);
                above.push(crossing);
            }
        }
        parts.push(below);
        rest = above;
    }
    parts.push(rest);
    parts
}

/// Counts one more piece, or fails if that exceeds [`QUADRATURE_MAX_INTERVALS`].
fn next_piece(pieces: usize) -> Result<usize, SolveError> {
    if pieces == QUADRATURE_MAX_INTERVALS {
        Trace::count(Counter::NotConverged, 1);
        return Err(SolveError::NotConverged);
    }
    Trace::count(Counter::QuadratureIntervals, 1);
    Ok(pieces + 1)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::math::{exp, sin, sqrt};

    /// The share of its size, and of 1 below it, by which an integral may differ between two ways of computing it and
    /// still be the same integral: the accuracy of a measurement, far above the rounding of either way and far below
    /// what a wrong integral differs by.
    const SAME_INTEGRAL: f64 = crate::MEASURE_ACCURACY;

    #[test]
    fn the_rule_is_exact_for_polynomials() {
        let x = Quadrature::integrate(|x| 3.0 * x * x + 2.0 * x + 1.0, 0.0, 2.0, 1e-12).expect("converges");
        assert!((x - 14.0).abs() <= 1e-13);
        let weights: f64 = kronrod_rule().iter().map(|r| r.1).sum();
        let gauss: f64 = kronrod_rule().iter().map(|r| r.2).sum();
        assert!((weights - 2.0).abs() <= 1e-15 && (gauss - 2.0).abs() <= 1e-15);
    }

    #[test]
    fn the_fixed_rule_is_exact_up_to_its_degree_and_agrees_with_the_adaptive_one() {
        // x^22 over [−1, 2]: (2²³ + 1) / 23, the highest degree the rule integrates exactly.
        let power = |x: f64| (0..KRONROD_EXACT_DEGREE).fold(1.0, |p, _| p * x);
        let exact = (8_388_608.0 + 1.0) / 23.0;
        assert!((Quadrature::kronrod(power, -1.0, 2.0) - exact).abs() <= 1e-9 * exact);
        // A smooth integrand that is no polynomial: the fixed rule is the first estimate of the adaptive one.
        let adaptive = Quadrature::integrate(sin, 0.0, 0.5, 1e-14).expect("converges");
        assert!((Quadrature::kronrod(sin, 0.0, 0.5) - adaptive).abs() <= 1e-14);
        assert_eq!(Quadrature::kronrod(|x: f64| x, 1.0, 1.0), 0.0);
    }

    #[test]
    fn smooth_integrands_meet_the_target() {
        let s = Quadrature::integrate(sin, 0.0, PI, 1e-12).expect("converges");
        assert!((s - 2.0).abs() <= 1e-12);
        let e = Quadrature::integrate(exp, -1.0, 1.0, 1e-12).expect("converges");
        assert!((e - (exp(1.0) - exp(-1.0))).abs() <= 1e-12);
    }

    #[test]
    fn kinks_are_subdivided() {
        let s = Quadrature::integrate(|x: f64| x.abs(), -1.0, 2.0, 1e-10).expect("converges");
        assert!((s - 2.5).abs() <= 1e-10);
        let r = Quadrature::integrate(sqrt, 0.0, 1.0, 1e-9).expect("converges");
        assert!((r - 2.0 / 3.0).abs() <= 1e-9);
    }

    #[test]
    fn an_empty_interval_integrates_to_zero() {
        assert_eq!(Quadrature::integrate(|_| 1.0, 1.0, 1.0, 1e-9), Ok(0.0));
    }

    #[test]
    fn a_nan_component_does_not_converge() {
        let r = Quadrature::integrate(|x| [x, f64::NAN], 0.0, 1.0, 1e-9);
        assert_eq!(r, Err(SolveError::NotConverged));
        assert_eq!(
            Quadrature::integrate(|_| f64::NAN, 0.0, 1.0, 1e-9),
            Err(SolveError::NotConverged)
        );
    }

    #[test]
    fn a_singularity_does_not_converge() {
        let r = Quadrature::integrate(|x: f64| 1.0 / x, 0.0, 1.0, 1e-9);
        assert_eq!(r, Err(SolveError::NotConverged));
    }

    #[test]
    fn integrate_2d_over_a_rectangle() {
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 1.0));
        let r = Quadrature::integrate_2d(|x, y| x * y, region, 1e-12).expect("converges");
        assert!((r - 1.0).abs() <= 1e-13);
        let square = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0));
        let e = Quadrature::integrate_2d(|x, y| exp(x + y), square, 1e-12).expect("converges");
        let side = exp(1.0) - exp(-1.0);
        assert!((e - side * side).abs() <= 1e-12);
    }

    #[test]
    fn integrate_triangle_is_exact_for_low_degree() {
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let area = Quadrature::integrate_triangle(|_, _| 1.0, a, b, c, 1e-12).expect("converges");
        assert!((area - 0.5).abs() <= 1e-15);
        let moment = Quadrature::integrate_triangle(|x, y| x * x * y, a, b, c, 1e-12).expect("converges");
        assert!((moment - 1.0 / 60.0).abs() <= 1e-15);
    }

    #[test]
    fn a_clockwise_triangle_has_the_negated_integral() {
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.5), Vec2::new(0.5, 1.5));
        let f = |x: f64, y: f64| exp(x) * y + 1.0;
        let counterclockwise = Quadrature::integrate_triangle(f, a, b, c, 1e-12).expect("converges");
        let clockwise = Quadrature::integrate_triangle(f, a, c, b, 1e-12).expect("converges");
        assert!(counterclockwise > 0.0);
        assert!((clockwise + counterclockwise).abs() <= 1e-12);
    }

    #[test]
    fn the_triangles_of_a_quad_sum_to_its_integral_also_where_one_is_folded() {
        // The rectangle a, b, c, d split along a–c, and fanned from a over a point e outside it: (b, c, e) runs
        // clockwise and cancels the triangle (b, e, c) that the fan covers outside the rectangle.
        let (a, b, c, d) = (
            Vec2::new(0.0, 0.0),
            Vec2::new(2.0, 0.0),
            Vec2::new(2.0, 1.0),
            Vec2::new(0.0, 1.0),
        );
        let e = Vec2::new(3.0, 0.5);
        let f = |x: f64, y: f64| exp(x) * y + x * x;
        let integral = |p, q, r| Quadrature::integrate_triangle(f, p, q, r, 1e-13).expect("converges");
        let split = integral(a, b, c) + integral(a, c, d);
        let fanned = integral(a, b, e) + integral(a, e, c) + integral(a, c, d) + integral(b, c, e);
        let exact = Quadrature::integrate_2d(f, Box2::new(a, c), 1e-13).expect("converges");
        assert!((split - exact).abs() <= 1e-12);
        assert!((fanned - exact).abs() <= 1e-12);
    }

    #[test]
    fn integrate_triangle_subdivides_for_rough_integrands() {
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0));
        let r = Quadrature::integrate_triangle(|x, y| sin(5.0 * x) * y, a, b, c, 1e-7).expect("converges");
        let reference = Quadrature::integrate(
            |x| {
                let h = 2.0 - x;
                sin(5.0 * x) * h * h * 0.5
            },
            0.0,
            2.0,
            1e-13,
        )
        .expect("converges");
        assert!((r - reference).abs() <= 1e-7);
    }

    #[test]
    fn several_components_integrate_together_as_each_alone() {
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0));
        let f = |x: f64, y: f64| sin(5.0 * x) * y;
        let g = |x: f64, y: f64| exp(x) * y * y;
        let both = Quadrature::integrate_triangle(|x, y| [f(x, y), g(x, y)], a, b, c, 1e-6).expect("converges");
        for (k, alone) in [
            Quadrature::integrate_triangle(f, a, b, c, 1e-6),
            Quadrature::integrate_triangle(g, a, b, c, 1e-6),
        ]
        .into_iter()
        .enumerate()
        {
            assert!((both[k] - alone.expect("converges")).abs() <= 2e-6);
        }
        let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0));
        let r = Quadrature::integrate_2d(|x, y| [x * y, 1.0], region, 1e-12).expect("converges");
        assert!((r[0] - 1.0).abs() <= 1e-13 && (r[1] - 2.0).abs() <= 1e-13);
        let i = Quadrature::integrate(|x| [x, x * x], 0.0, 3.0, 1e-12).expect("converges");
        assert!((i[0] - 4.5).abs() <= 1e-13 && (i[1] - 9.0).abs() <= 1e-12);
    }

    #[test]
    fn the_worst_component_decides_the_subdivision() {
        assert_eq!([1.0, -3.0, 2.0].magnitude(), 3.0);
        assert_eq!((-2.5f64).magnitude(), 2.5);
        assert!([1.0, f64::NAN].magnitude().is_nan() && f64::NAN.magnitude().is_nan());
        assert_eq!([1.0, 2.0].plus([3.0, 4.0]).times(0.5), [2.0, 3.0]);
        assert_eq!(<[f64; 2]>::ZERO, [0.0, 0.0]);
    }

    /// |x − 1|³ + |y − 1/2|³: smooth but for the third derivative, which jumps on the lines x = 1 and y = 1/2.
    fn kinked(x: f64, y: f64) -> f64 {
        let (dx, dy) = ((x - 1.0).abs(), (y - 0.5).abs());
        dx * dx * dx + dy * dy * dy
    }

    #[test]
    fn a_triangle_in_cells_converges_where_its_integrand_has_kinks_on_the_lines() {
        // Over the triangle (0, 0), (2, 0), (0, 2): ∫ |x − 1|³ (2 − x) dx = 1/2 and ∫ |y − 1/2|³ (2 − y) dy = 131/320.
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0));
        let exact = 0.5 + 131.0 / 320.0;
        let target = 1e-13;
        let cells =
            Quadrature::integrate_triangle_in_cells(kinked, a, b, c, &[1.0], &[0.5], target).expect("converges");
        assert!((cells - exact).abs() <= target);
        assert_eq!(
            Quadrature::integrate_triangle(kinked, a, b, c, target),
            Err(SolveError::NotConverged),
            "across the kinks the rule does not reach the target"
        );
        let clockwise =
            Quadrature::integrate_triangle_in_cells(kinked, a, c, b, &[1.0], &[0.5], target).expect("converges");
        assert!((clockwise + exact).abs() <= target);
    }

    #[test]
    fn the_parts_of_a_triangle_in_cells_sum_to_the_triangle() {
        // A smooth integrand, cut by many lines in both directions, some through corners and some outside: the same
        // integral as the triangle in one piece, and the parts cover it exactly once.
        let (a, b, c) = (Vec2::new(0.2, 0.1), Vec2::new(2.3, 0.7), Vec2::new(0.9, 1.9));
        let f = |x: f64, y: f64| exp(x) * y + x * x;
        let xs = [-1.0, 0.2, 0.5, 0.9, 1.0, 1.7, 2.0, 3.0];
        let ys = [0.0, 0.4, 0.7, 1.0, 1.25, 1.9];
        let whole = Quadrature::integrate_triangle(f, a, b, c, 1e-12).expect("converges");
        let cells = Quadrature::integrate_triangle_in_cells(f, a, b, c, &xs, &ys, 1e-12).expect("converges");
        assert!((cells - whole).abs() <= 2e-12);
        let area = Quadrature::integrate_triangle_in_cells(|_, _| 1.0, a, b, c, &xs, &ys, 1e-12).expect("converges");
        assert!((area - 0.5 * Vec2::double_area(a, b, c)).abs() <= 1e-14);
    }

    #[test]
    fn a_triangle_without_lines_inside_is_integrated_in_one_piece() {
        let (a, b, c) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.5), Vec2::new(0.5, 1.5));
        let f = |x: f64, y: f64| exp(x) * y + 1.0;
        // The special case against the general one: the same integral within the accuracy of a measurement.
        let whole = Quadrature::integrate_triangle(f, a, b, c, 1e-12).expect("converges");
        let same = |x: f64| (x - whole).abs() <= SAME_INTEGRAL * whole.abs().max(1.0);
        let outside = Quadrature::integrate_triangle_in_cells(f, a, b, c, &[-1.0, 0.0, 2.0], &[0.0, 1.5, 4.0], 1e-12)
            .expect("converges");
        assert!(same(outside), "{outside} against {whole}");
        let none = Quadrature::integrate_triangle_in_cells(f, a, b, c, &[], &[], 1e-12).expect("converges");
        assert!(same(none), "{none} against {whole}");
        let p = Vec2::new(1.0, 1.0);
        assert_eq!(
            Quadrature::integrate_triangle_in_cells(|_, _| 1.0, p, p, Vec2::new(2.0, 2.0), &[1.5], &[1.5], 1e-9),
            Ok(0.0)
        );
    }

    #[test]
    fn a_degenerate_triangle_integrates_to_zero() {
        let p = Vec2::new(1.0, 1.0);
        assert_eq!(
            Quadrature::integrate_triangle(|_, _| 1.0, p, p, Vec2::new(2.0, 2.0), 1e-9),
            Ok(0.0)
        );
    }
}
