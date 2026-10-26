//! Exact predicates in the plane: on which side of a line a point lies, and whether a point lies inside the circle
//! through three others. Both decide by the sign of a determinant, and a wrong sign makes a triangulation
//! inconsistent (e.g. flips that never end on four points of a circle, as every sampled circle delivers).
//!
//! Adaptive: the determinant is first computed in `f64` with a bound of its rounding error; only if the value lies
//! within the bound is it computed exactly as a sum of non-overlapping `f64` numbers (an expansion), whose sign is that
//! of its largest component. Every operation is a correctly rounded basic operation of IEEE 754, without fused
//! multiply-add, so the result is the same on every platform.

use pm_numerics::Vec2;

/// Half the spacing of `f64` numbers at 1: the relative rounding error of a basic operation, 2⁻⁵³. Follows from the
/// format.
const EPSILON: f64 = f64::EPSILON / 2.0;

/// Splits an `f64` into two halves of 26 bits for the exact product without fused multiply-add: 2²⁷ + 1, with 27 =
/// ⌈53 / 2⌉. Follows from the format.
const SPLITTER: f64 = 134_217_729.0;

/// Relative bound of the rounding error of the orientation in `f64`, (3 + 16 ε) ε: three roundings of the products
/// and differences, with the second-order terms. Follows from the error analysis of the formula.
const ORIENT_BOUND: f64 = (3.0 + 16.0 * EPSILON) * EPSILON;

/// Relative bound of the rounding error of the in-circle determinant in `f64`, (10 + 96 ε) ε, with the permanent of
/// the absolute values. Follows from the error analysis of the formula.
const INCIRCLE_BOUND: f64 = (10.0 + 96.0 * EPSILON) * EPSILON;

/// The sign of the orientation of c against the line from a to b: positive if c lies left of a → b (a, b, c
/// counterclockwise), negative if right, zero if the three are collinear. Exact.
///
/// # Cost
/// Two products and a comparison; near collinearity an exact evaluation with a few allocations.
pub fn orient(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    let left = (a.x - c.x) * (b.y - c.y);
    let right = (a.y - c.y) * (b.x - c.x);
    let det = left - right;
    let bound = ORIENT_BOUND * (left.abs() + right.abs());
    if det > bound || -det > bound {
        return det.signum();
    }
    let acx = two_diff(a.x, c.x);
    let bcy = two_diff(b.y, c.y);
    let acy = two_diff(a.y, c.y);
    let bcx = two_diff(b.x, c.x);
    let l = product(&acx, &bcy);
    let r = product(&acy, &bcx);
    sign(&sum(&l, &negate(&r)))
}

/// The sign of the in-circle determinant: positive if d lies inside the circle through a, b, c (counterclockwise),
/// negative if outside, zero if on it. Exact.
///
/// # Preconditions
/// a, b, c are counterclockwise (otherwise the sign is reversed).
///
/// # Cost
/// About twenty products and a comparison; near the circle an exact evaluation with allocations.
pub fn in_circle(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> f64 {
    let (adx, ady) = (a.x - d.x, a.y - d.y);
    let (bdx, bdy) = (b.x - d.x, b.y - d.y);
    let (cdx, cdy) = (c.x - d.x, c.y - d.y);
    let alift = adx * adx + ady * ady;
    let blift = bdx * bdx + bdy * bdy;
    let clift = cdx * cdx + cdy * cdy;
    let det = alift * (bdx * cdy - cdx * bdy) + blift * (cdx * ady - adx * cdy) + clift * (adx * bdy - bdx * ady);
    let permanent = alift * ((bdx * cdy).abs() + (cdx * bdy).abs())
        + blift * ((cdx * ady).abs() + (adx * cdy).abs())
        + clift * ((adx * bdy).abs() + (bdx * ady).abs());
    let bound = INCIRCLE_BOUND * permanent;
    if det > bound || -det > bound {
        return det.signum();
    }
    let ax = two_diff(a.x, d.x);
    let ay = two_diff(a.y, d.y);
    let bx = two_diff(b.x, d.x);
    let by = two_diff(b.y, d.y);
    let cx = two_diff(c.x, d.x);
    let cy = two_diff(c.y, d.y);
    let lift = |x: &[f64], y: &[f64]| sum(&product(x, x), &product(y, y));
    let cross = |x1: &[f64], y1: &[f64], x2: &[f64], y2: &[f64]| sum(&product(x1, y2), &negate(&product(x2, y1)));
    let ta = product(&lift(&ax, &ay), &cross(&bx, &by, &cx, &cy));
    let tb = product(&lift(&bx, &by), &cross(&cx, &cy, &ax, &ay));
    let tc = product(&lift(&cx, &cy), &cross(&ax, &ay, &bx, &by));
    sign(&sum(&sum(&ta, &tb), &tc))
}

/// a + b as a rounded sum and its exact error.
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let bv = x - a;
    let av = x - bv;
    (x, (a - av) + (b - bv))
}

/// a − b exactly, as an expansion of two components, smaller first.
fn two_diff(a: f64, b: f64) -> [f64; 2] {
    let x = a - b;
    let bv = a - x;
    let av = x + bv;
    [(a - av) + (bv - b), x]
}

/// The halves of `a` for the exact product.
fn split(a: f64) -> (f64, f64) {
    let c = SPLITTER * a;
    let big = c - a;
    let hi = c - big;
    (hi, a - hi)
}

/// a · b as a rounded product and its exact error.
fn two_product(a: f64, b: f64) -> (f64, f64) {
    let x = a * b;
    let (ahi, alo) = split(a);
    let (bhi, blo) = split(b);
    let err = x - ahi * bhi - alo * bhi - ahi * blo;
    (x, alo * blo - err)
}

/// The exact sum of two expansions, without zero components.
fn sum(e: &[f64], f: &[f64]) -> Vec<f64> {
    let mut out: Vec<f64> = e.to_vec();
    for &b in f {
        let mut q = b;
        let mut next = Vec::with_capacity(out.len() + 1);
        for &x in &out {
            let (s, err) = two_sum(q, x);
            if err != 0.0 {
                next.push(err);
            }
            q = s;
        }
        if q != 0.0 {
            next.push(q);
        }
        out = next;
    }
    out
}

/// The exact product of two expansions.
fn product(e: &[f64], f: &[f64]) -> Vec<f64> {
    let mut out = Vec::new();
    for &b in f {
        let mut scaled = Vec::with_capacity(2 * e.len());
        for &x in e {
            let (p, err) = two_product(x, b);
            scaled.push(err);
            scaled.push(p);
        }
        out = sum(&out, &scaled);
    }
    out
}

/// The negated expansion.
fn negate(e: &[f64]) -> Vec<f64> {
    e.iter().map(|x| -x).collect()
}

/// The sign of an expansion: that of its largest component, the last one that is not zero.
fn sign(e: &[f64]) -> f64 {
    e.iter().rev().find(|&&x| x != 0.0).map_or(0.0, |x| x.signum())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn orientation_of_clear_and_collinear_points() {
        let (a, b) = (Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0));
        assert_eq!(orient(a, b, Vec2::new(0.5, 1.0)), 1.0);
        assert_eq!(orient(a, b, Vec2::new(0.5, -1.0)), -1.0);
        assert_eq!(orient(a, b, Vec2::new(7.0, 0.0)), 0.0);
    }

    #[test]
    fn orientation_near_collinear_is_exact() {
        // Points on the line y = x, shifted by one unit in the last place: the f64 formula cannot tell, the
        // expansion can.
        let a = Vec2::new(0.5, 0.5);
        let b = Vec2::new(12.0, 12.0);
        let c = Vec2::new(24.0, 24.0);
        assert_eq!(orient(a, b, c), 0.0);
        let up = Vec2::new(24.0, f64::from_bits(24.0_f64.to_bits() + 1));
        assert_eq!(orient(a, b, up), 1.0);
        let down = Vec2::new(24.0, f64::from_bits(24.0_f64.to_bits() - 1));
        assert_eq!(orient(a, b, down), -1.0);
        let big = Vec2::new(1e16, 1e16 + 2.0);
        assert_eq!(orient(Vec2::new(1.0, 1.0), Vec2::new(1e15, 1e15), big), 1.0);
    }

    #[test]
    fn in_circle_of_clear_and_cocircular_points() {
        let (a, b, c) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), Vec2::new(-1.0, 0.0));
        assert_eq!(in_circle(a, b, c, Vec2::new(0.0, 0.0)), 1.0);
        assert_eq!(in_circle(a, b, c, Vec2::new(0.0, -2.0)), -1.0);
        assert_eq!(in_circle(a, b, c, Vec2::new(0.0, -1.0)), 0.0);
    }

    #[test]
    fn in_circle_near_the_circle_is_exact() {
        let (a, b, c) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), Vec2::new(-1.0, 0.0));
        let below = f64::from_bits((-1.0_f64).to_bits() + 1);
        assert_eq!(in_circle(a, b, c, Vec2::new(0.0, below)), -1.0);
        let above = f64::from_bits((-1.0_f64).to_bits() - 1);
        assert_eq!(in_circle(a, b, c, Vec2::new(0.0, above)), 1.0);
    }

    #[test]
    fn the_exact_arithmetic_of_expansions() {
        assert_eq!(two_sum(1.0, 1e-20), (1.0, 1e-20));
        assert_eq!(two_diff(1.0, 1e-20), [-1e-20, 1.0]);
        let (p, e) = two_product(1.0 + EPSILON * 2.0, 1.0 + EPSILON * 2.0);
        assert_eq!(p, 1.0 + 4.0 * EPSILON);
        assert_eq!(e, 4.0 * EPSILON * EPSILON);
        assert_eq!(sign(&sum(&[1e-30, 1.0], &[-1.0])), 1.0);
        assert_eq!(sign(&[]), 0.0);
    }
}
