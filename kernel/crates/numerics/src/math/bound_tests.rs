//! The error bounds of the functions that are not rounded correctly ([`SIN_COS_ERROR_ULPS`], [`ASIN_ERROR_ULPS`],
//! [`ACOS_ERROR_ULPS`], [`ATAN2_ERROR_ULPS`]) against an exact reference: for a million arguments each from a fixed
//! seed, the computed value lies within its bound of the exact value, in units in the last place of the exact value.
//!
//! The reference computes in double-doubles, some 104 bits: the sine and the cosine of the angle reduced by the four
//! pieces of π/2 (each multiple exact for the angles up to 2²⁰ taken here) by their Taylor series, the inverse functions
//! by two steps of Newton's method on the sine (or on the angle of a point) from the value under test. Its error lies
//! some fifty bits below a unit of the result, also near a multiple of π/2, where the pieces keep more than 100 bits of
//! the remainder.

use super::tables::{HALF_PI, HALF_PI_PIECES};
use super::*;
use crate::bound::UpperBound;
use crate::exact::{two_product, two_sum};
use crate::hasher::SplitMix64;
use crate::range::Range;

/// The arguments per function: a million.
const INPUTS: usize = 1_000_000;

/// The seed of the arguments.
const SEED: u64 = 0x7a1c_e5b0_0d5e_ed01;

/// The largest angle the reference reduces: 2²⁰, below which k times a piece of π/2 is exact.
const LARGEST_ANGLE: f64 = 1_048_576.0;

/// The terms of the Taylor series of the reference: up to the power 2 · 15 + 1, whose term is below 2⁻¹²⁰ for an
/// angle up to π/4.
const SERIES_TERMS: usize = 15;

/// A double-double: the value hi + lo with |lo| at most half a unit of hi.
type Double = (f64, f64);

fn neg(a: Double) -> Double {
    (-a.0, -a.1)
}

fn sub(a: Double, b: Double) -> Double {
    add_double(a, neg(b))
}

fn scale(a: Double, f: f64) -> Double {
    mul_double(a, (f, 0.0))
}

fn div(a: Double, b: Double) -> Double {
    let q = a.0 / b.0;
    let r = sub(a, mul_double(b, (q, 0.0)));
    add_double((q, 0.0), (r.0 / b.0, 0.0))
}

/// sin r and cos r for a double-double |r| ≤ π/4 (and a little beyond), by their Taylor series.
fn sin_cos_series(r: Double) -> (Double, Double) {
    let z = mul_double(r, r);
    let (mut sine, mut cosine) = ((0.0, 0.0), (0.0, 0.0));
    let (mut s_term, mut c_term) = (r, (1.0, 0.0));
    for n in 0..SERIES_TERMS {
        sine = add_double(sine, s_term);
        cosine = add_double(cosine, c_term);
        let k = (2 * n + 2) as f64;
        s_term = neg(scale(mul_double(s_term, z), 1.0 / (k * (k + 1.0))));
        c_term = neg(scale(mul_double(c_term, z), 1.0 / ((k - 1.0) * k)));
    }
    (sine, cosine)
}

/// The quadrant k mod 4 and x − k π/2 as a double-double for |x| ≤ [`LARGEST_ANGLE`]: the products of k with the
/// pieces are exact, their sums carried.
fn reduce(x: Double) -> (u64, Double) {
    let k = (x.0 * (2.0 / std::f64::consts::PI)).round();
    let mut r = x;
    for piece in HALF_PI_PIECES {
        r = sub(r, (k * piece, 0.0));
    }
    ((k as i64).rem_euclid(4) as u64, r)
}

/// sin x and cos x of a double-double angle up to [`LARGEST_ANGLE`].
fn sin_cos_exact(x: Double) -> (Double, Double) {
    let (quadrant, r) = reduce(x);
    let (s, c) = sin_cos_series(r);
    match quadrant {
        0 => (s, c),
        1 => (c, neg(s)),
        2 => (neg(s), neg(c)),
        _ => (neg(c), s),
    }
}

/// √v as a double-double: the root corrected by its residual.
fn sqrt_exact(v: f64) -> Double {
    let s = sqrt(v);
    let (p, e) = two_product(s, s);
    let residual = ((v - p) - e) / (2.0 * s);
    two_sum(s, residual)
}

/// arcsin of a double-double |a| ≤ 0.72 by Newton's method on the sine from `start`.
fn asin_newton(a: Double, start: f64) -> Double {
    let mut y = (start, 0.0);
    for _ in 0..2 {
        let (s, c) = sin_cos_series(y);
        y = sub(y, div(sub(s, a), c));
    }
    y
}

/// arcsin x, exactly up to the reference's accuracy: directly up to 1/2, beyond as π/2 − 2 arcsin √((1 − |x|)/2).
fn asin_exact(x: f64) -> Double {
    if x.abs() <= 0.5 {
        return asin_newton((x, 0.0), asin(x));
    }
    let root = sqrt_exact((1.0 - x.abs()) * 0.5);
    let half = sub(HALF_PI, scale(asin_newton(root, asin(root.0)), 2.0));
    if x < 0.0 { neg(half) } else { half }
}

/// arccos x: π/2 − arcsin x up to 1/2, beyond 2 arcsin √((1 − |x|)/2), from π for a negative x.
fn acos_exact(x: f64) -> Double {
    if x.abs() <= 0.5 {
        return sub(HALF_PI, asin_newton((x, 0.0), asin(x)));
    }
    let root = sqrt_exact((1.0 - x.abs()) * 0.5);
    let twice = scale(asin_newton(root, asin(root.0)), 2.0);
    if x < 0.0 {
        sub(scale(HALF_PI, 2.0), twice)
    } else {
        twice
    }
}

/// atan2(y, x) by Newton's method on x sin θ − y cos θ, whose derivative x cos θ + y sin θ is |(x, y)| at the root.
fn atan2_exact(y: f64, x: f64) -> Double {
    let mut theta = (atan2(y, x), 0.0);
    for _ in 0..2 {
        let (s, c) = sin_cos_exact(theta);
        let f = sub(mul_double(s, (x, 0.0)), mul_double(c, (y, 0.0)));
        let slope = add_double(mul_double(c, (x, 0.0)), mul_double(s, (y, 0.0)));
        theta = sub(theta, div(f, slope));
    }
    theta
}

/// The distance of `value` from the exact `reference` in units in the last place of the exact value (the unit of the
/// binade it lies in, the lower one where the head rounds up to a power of two).
fn ulps_from(value: f64, reference: Double) -> f64 {
    if reference.0 == 0.0 {
        return if value == 0.0 { 0.0 } else { f64::INFINITY };
    }
    let difference = sub((value, 0.0), reference);
    let head = reference.0.abs();
    let exponent = ((head.to_bits() >> 52) & 0x7ff) as i32 - 1023;
    let at_power = head.to_bits() & ((1 << 52) - 1) == 0;
    let below = at_power && (reference.1 != 0.0) && (reference.1.is_sign_negative() != reference.0.is_sign_negative());
    let unit = (if below { exponent - 1 } else { exponent } - 52) as f64;
    (difference.0 + difference.1).abs() / pow(2.0, unit)
}

/// The arguments: uniform over a few periods, spread over the magnitudes up to [`LARGEST_ANGLE`], and next to the
/// multiples of π/2, where the reduction cancels.
fn angles(numbers: &mut SplitMix64) -> Vec<f64> {
    let mut out = Vec::with_capacity(INPUTS);
    while out.len() < INPUTS {
        let unit = (numbers.next_u64() >> 11) as f64 / (1_u64 << 53) as f64;
        let x = match out.len() % 3 {
            0 => (unit - 0.5) * 20.0,
            1 => pow(2.0, unit * 50.0 - 30.0) * if numbers.next_u64() & 1 == 0 { 1.0 } else { -1.0 },
            _ => {
                let k = (numbers.next_u64() % 600_000) as f64;
                let m = k * (HALF_PI.0 + HALF_PI.1);
                f64::from_bits(m.to_bits().wrapping_add(numbers.next_u64() % 5).wrapping_sub(2))
            }
        };
        if x.is_finite() && x.abs() <= LARGEST_ANGLE {
            out.push(x);
        }
    }
    out
}

/// The largest error of `f` against `exact` over `xs`, in units in the last place, with its argument.
fn largest_error(xs: &[f64], f: impl Fn(f64) -> f64, exact: impl Fn(f64) -> Double) -> (f64, f64) {
    xs.iter()
        .map(|&x| (ulps_from(f(x), exact(x)), x))
        .fold((0.0, 0.0), |worst, e| if e.0 > worst.0 { e } else { worst })
}

#[test]
fn the_transcendental_functions_lie_within_their_error_bounds() {
    let mut numbers = SplitMix64::new(SEED);
    let xs = angles(&mut numbers);
    let (sine, at) = largest_error(&xs, sin, |x| sin_cos_exact((x, 0.0)).0);
    assert!(sine <= f64::from(SIN_COS_ERROR_ULPS), "sin: {sine} units at {at:e}");
    let (cosine, at) = largest_error(&xs, cos, |x| sin_cos_exact((x, 0.0)).1);
    assert!(cosine <= f64::from(SIN_COS_ERROR_ULPS), "cos: {cosine} units at {at:e}");
    // The enclosures of a range hold the exact values.
    let holds = |r: Range, exact: Double| {
        let lower = sub((r.lo(), 0.0), exact);
        let upper = sub((r.hi(), 0.0), exact);
        lower.0 + lower.1 <= 0.0 && upper.0 + upper.1 >= 0.0
    };
    for &x in xs.iter().step_by(10) {
        let (s, c) = Range::sine_cosine(x);
        let (es, ec) = sin_cos_exact((x, 0.0));
        assert!(holds(s, es) && holds(c, ec), "the ranges of sin and cos at {x:e}");
    }
    // The arguments of the inverse functions: uniform over [−1, 1], and near ±1/2 and ±1, where the branches meet.
    let ys: Vec<f64> = (0..INPUTS)
        .map(|i| {
            let unit = (numbers.next_u64() >> 11) as f64 / (1_u64 << 53) as f64;
            let sign = if i % 8 < 4 { 1.0 } else { -1.0 };
            let magnitude = match i % 4 {
                0 | 1 => 2.0 * unit - 1.0,
                2 => 0.5 + (unit - 0.5) * 1e-6,
                _ => 1.0 - unit * 1e-3,
            };
            sign * magnitude
        })
        .collect();
    let (arcsine, at) = largest_error(&ys, asin, asin_exact);
    assert!(arcsine <= f64::from(ASIN_ERROR_ULPS), "asin: {arcsine} units at {at:e}");
    for &y in ys.iter().step_by(10) {
        let bound = UpperBound::arcsine(UpperBound::new(y.abs())).value();
        let exact = asin_exact(y.abs());
        assert!(bound - exact.0 - exact.1 >= 0.0, "the bound of the arcsine at {y:e}");
    }
    let (arccosine, at) = largest_error(&ys, acos, acos_exact);
    assert!(
        arccosine <= f64::from(ACOS_ERROR_ULPS),
        "acos: {arccosine} units at {at:e}"
    );
    let mut angle: f64 = 0.0;
    for i in 0..INPUTS {
        let (x, y) = (xs[i] * 1e-3, xs[(i * 7 + 1) % INPUTS] * 1e-3);
        if x == 0.0 && y == 0.0 {
            continue;
        }
        let e = ulps_from(atan2(y, x), atan2_exact(y, x));
        assert!(e <= f64::from(ATAN2_ERROR_ULPS), "atan2: {e} units at ({y:e}, {x:e})");
        angle = angle.max(e);
    }
    // The measured largest errors, which the derivations bound from above.
    assert!(sine <= 1.0 && cosine <= 1.0, "sin {sine}, cos {cosine}");
    assert!(
        arcsine <= 1.5 && arccosine <= 1.5 && angle <= 1.5,
        "asin {arcsine}, acos {arccosine}, atan2 {angle}"
    );
}
