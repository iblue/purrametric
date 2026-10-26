//! Adaptive numerical integration over intervals, rectangles and triangles.
//!
//! Every rule estimates its own error; a piece whose estimate exceeds its share of the target (proportional to its
//! length or area) is subdivided. Pieces are processed depth first, left before right, and their results are summed
//! in that order, so that the sum is the same bits on every platform.

use pm_trace::{Counter, Trace};

use crate::boxes::Box2;
use crate::solve::SolveError;
use crate::vector::Vec2;

/// Most pieces (subintervals, cells or triangles) of one adaptive integration. Smooth integrands reach targets near the
/// rounding of `f64` in a few dozen pieces; a thousand allows kinks and nearly singular integrands while bounding the
/// cost to 15,000 evaluations on an interval, 225,000 on a rectangle and 35,000 on a triangle.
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

/// The 7-point rule of degree 5 for triangles (Radon), in barycentric coordinates with weights summing to 1. The
/// entries are (α, β, weight): the point (α, β, β) and its permutations; α = β = ⅓ is the centroid. Exact values:
/// β₁ = (6 + √15)/21, α₁ = 1 − 2β₁, w₁ = (155 + √15)/1200; β₂ = (6 − √15)/21, α₂ = 1 − 2β₂, w₂ = (155 − √15)/1200;
/// w₀ = 9/40.
const TRIANGLE_ORBITS: [(f64, f64, f64); 2] = [
    (0.05971587178976982, 0.4701420641051151, 0.1323941527885062),
    (0.7974269853530873, 0.10128650732345634, 0.12593918054482714),
];

/// Weight of the centroid in the triangle rule, 9/40.
const TRIANGLE_CENTROID_WEIGHT: f64 = 9.0 / 40.0;

/// Adaptive integration.
pub enum Quadrature {}

impl Quadrature {
    /// The integral of `f` over [a, b], adaptive with Gauss-Kronrod (7/15 points): a subinterval whose error estimate
    /// |K15 − G7| is above its share of `target` is halved.
    ///
    /// # Preconditions
    /// a ≤ b, both finite; `target` > 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`QUADRATURE_MAX_INTERVALS`] subintervals would be needed.
    ///
    /// # Cost
    /// 15 evaluations of `f` per subinterval; a stack of pending subintervals.
    pub fn integrate(mut f: impl FnMut(f64) -> f64, a: f64, b: f64, target: f64) -> Result<f64, SolveError> {
        assert!(
            a <= b && a.is_finite() && b.is_finite(),
            "integration over a finite interval a <= b"
        );
        assert!(target > 0.0, "the target of an integration is positive, got {target}");
        let rule = kronrod_rule();
        let total = b - a;
        let mut sum = 0.0;
        let mut pieces = 0;
        let mut stack = vec![(a, b)];
        while let Some((lo, hi)) = stack.pop() {
            pieces = next_piece(pieces)?;
            let (half, mid) = ((hi - lo) * 0.5, lo + (hi - lo) * 0.5);
            let (mut kronrod, mut gauss) = (0.0, 0.0);
            for &(x, wk, wg) in &rule {
                let v = f(mid + half * x);
                kronrod += wk * v;
                gauss += wg * v;
            }
            let (kronrod, error) = (kronrod * half, ((kronrod - gauss) * half).abs());
            if total == 0.0 || error <= target * (hi - lo) / total {
                sum += kronrod;
            } else {
                stack.push((mid, hi));
                stack.push((lo, mid));
            }
        }
        Ok(sum)
    }

    /// The integral of `f` over a rectangle, with the tensor product of the Gauss-Kronrod rules: a cell whose error
    /// estimate is above its share of `target` (by area) is split into four.
    ///
    /// # Preconditions
    /// `region` is non-empty and finite; `target` > 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`QUADRATURE_MAX_INTERVALS`] cells would be needed.
    ///
    /// # Cost
    /// 225 evaluations of `f` per cell.
    pub fn integrate_2d(mut f: impl FnMut(f64, f64) -> f64, region: Box2, target: f64) -> Result<f64, SolveError> {
        let finite = [region.min, region.max]
            .iter()
            .all(|p| p.x.is_finite() && p.y.is_finite());
        assert!(
            !region.is_empty() && finite,
            "integration over a non-empty, finite rectangle"
        );
        assert!(target > 0.0, "the target of an integration is positive, got {target}");
        let rule = kronrod_rule();
        let area = |b: &Box2| (b.max.x - b.min.x) * (b.max.y - b.min.y);
        let total = area(&region);
        let mut sum = 0.0;
        let mut pieces = 0;
        let mut stack = vec![region];
        while let Some(cell) = stack.pop() {
            pieces = next_piece(pieces)?;
            let half = (cell.max - cell.min) * 0.5;
            let mid = cell.min + half;
            let (mut kronrod, mut gauss) = (0.0, 0.0);
            for &(x, wkx, wgx) in &rule {
                for &(y, wky, wgy) in &rule {
                    let v = f(mid.x + half.x * x, mid.y + half.y * y);
                    kronrod += wkx * wky * v;
                    gauss += wgx * wgy * v;
                }
            }
            let jacobian = half.x * half.y;
            let (kronrod, error) = (kronrod * jacobian, ((kronrod - gauss) * jacobian).abs());
            if total == 0.0 || error <= target * area(&cell) / total {
                sum += kronrod;
            } else {
                let quadrants = [
                    Box2::new(cell.min, mid),
                    Box2::new(Vec2::new(mid.x, cell.min.y), Vec2::new(cell.max.x, mid.y)),
                    Box2::new(Vec2::new(cell.min.x, mid.y), Vec2::new(mid.x, cell.max.y)),
                    Box2::new(mid, cell.max),
                ];
                stack.extend(quadrants.into_iter().rev());
            }
        }
        Ok(sum)
    }

    /// The integral of `f` over the triangle a, b, c, with the 7-point rule of degree 5 and division into four: the
    /// error of a triangle is estimated as the difference between the rule on it and the sum of the rule on its four
    /// halves; above its share of `target` (by area) each half is treated in turn. For example the mass properties
    /// over the triangulation of a face in its parameter space.
    ///
    /// # Preconditions
    /// The corners are finite; `target` > 0. A degenerate triangle has the integral 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`QUADRATURE_MAX_INTERVALS`] triangles would be needed.
    ///
    /// # Cost
    /// 35 evaluations of `f` per triangle (the rule on it and on its four halves).
    pub fn integrate_triangle(
        mut f: impl FnMut(f64, f64) -> f64,
        a: Vec2,
        b: Vec2,
        c: Vec2,
        target: f64,
    ) -> Result<f64, SolveError> {
        assert!(
            [a, b, c].iter().all(|p| p.x.is_finite() && p.y.is_finite()),
            "integration over a finite triangle"
        );
        assert!(target > 0.0, "the target of an integration is positive, got {target}");
        let area = |a: Vec2, b: Vec2, c: Vec2| ((b - a).cross(c - a) * 0.5).abs();
        let total = area(a, b, c);
        if total == 0.0 {
            return Ok(0.0);
        }
        let mut rule = |a: Vec2, b: Vec2, c: Vec2| -> f64 {
            let at = |l: [f64; 3]| a * l[0] + b * l[1] + c * l[2];
            let centroid = a * (1.0 / 3.0) + b * (1.0 / 3.0) + c * (1.0 / 3.0);
            let mut s = TRIANGLE_CENTROID_WEIGHT * f(centroid.x, centroid.y);
            for &(alpha, beta, w) in &TRIANGLE_ORBITS {
                for l in [[alpha, beta, beta], [beta, alpha, beta], [beta, beta, alpha]] {
                    let p = at(l);
                    s += w * f(p.x, p.y);
                }
            }
            s * area(a, b, c)
        };
        let halves = |a: Vec2, b: Vec2, c: Vec2| {
            let (ab, bc, ca) = ((a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5);
            [(a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca)]
        };
        let mut sum = 0.0;
        let mut pieces = 0;
        let mut stack = vec![(a, b, c)];
        while let Some((a, b, c)) = stack.pop() {
            pieces = next_piece(pieces)?;
            let coarse = rule(a, b, c);
            let parts = halves(a, b, c);
            let fine = parts.iter().fold(0.0, |s, &(p, q, r)| s + rule(p, q, r));
            if (fine - coarse).abs() <= target * area(a, b, c) / total {
                sum += fine;
            } else {
                stack.extend(parts.into_iter().rev());
            }
        }
        Ok(sum)
    }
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

    #[test]
    fn the_rule_is_exact_for_polynomials() {
        let x = Quadrature::integrate(|x| 3.0 * x * x + 2.0 * x + 1.0, 0.0, 2.0, 1e-12).expect("converges");
        assert!((x - 14.0).abs() <= 1e-13);
        let weights: f64 = kronrod_rule().iter().map(|r| r.1).sum();
        let gauss: f64 = kronrod_rule().iter().map(|r| r.2).sum();
        assert!((weights - 2.0).abs() <= 1e-15 && (gauss - 2.0).abs() <= 1e-15);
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
    fn a_degenerate_triangle_integrates_to_zero() {
        let p = Vec2::new(1.0, 1.0);
        assert_eq!(
            Quadrature::integrate_triangle(|_, _| 1.0, p, p, Vec2::new(2.0, 2.0), 1e-9),
            Ok(0.0)
        );
    }
}
