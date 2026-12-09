//! The elementary functions against the math library of the platform as an independent reference (the methods of
//! `f64`, within a unit in the last place of the exact value on the platforms the tests run on), in units in the last
//! place (ulp) of the reference, over spread samples of their ranges; and their special values.
#![allow(
    clippy::disallowed_methods,
    reason = "the math library of the platform as an independent reference"
)]

use std::f64::consts::{E, FRAC_PI_2, FRAC_PI_4, PI};

use super::*;

/// The distance of two finite numbers of one sign in units in the last place: the difference of their bits.
fn ulps(a: f64, b: f64) -> u64 {
    if a == b {
        return 0;
    }
    if a.is_sign_negative() != b.is_sign_negative() {
        return a.abs().to_bits() + b.abs().to_bits();
    }
    a.to_bits().abs_diff(b.to_bits())
}

/// `n` numbers spread over [lo, hi] by a fixed sequence (a linear congruential generator), with the ends.
fn samples(lo: f64, hi: f64, n: usize) -> Vec<f64> {
    let mut state: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut out = vec![lo, hi];
    for _ in 0..n {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        let u = (state >> 11) as f64 / (1u64 << 53) as f64;
        out.push(lo + (hi - lo) * u);
    }
    out
}

/// The same numbers spread over the magnitudes 2^lo … 2^hi, both signs.
fn magnitudes(lo: i32, hi: i32, n: usize) -> Vec<f64> {
    samples(lo as f64, hi as f64, n)
        .into_iter()
        .enumerate()
        .map(|(i, e)| {
            let v = e.exp2();
            if i % 2 == 0 { v } else { -v }
        })
        .collect()
}

/// The largest distance of `ours` from `theirs` over `xs`, in ulps, with the argument where it occurs.
fn worst(xs: &[f64], ours: impl Fn(f64) -> f64, theirs: impl Fn(f64) -> f64) -> (u64, f64) {
    xs.iter()
        .map(|&x| (ulps(ours(x), theirs(x)), x))
        .max_by_key(|&(d, _)| d)
        .expect("samples")
}

/// Checks that `ours` is within `limit` ulps of `theirs` over `xs`.
fn check(name: &str, xs: &[f64], limit: u64, ours: impl Fn(f64) -> f64, theirs: impl Fn(f64) -> f64) {
    let (d, x) = worst(xs, ours, theirs);
    assert!(d <= limit, "{name}: {d} ulps at {x:e}");
}

/// 2^k exactly, also where the power is subnormal.
fn power_of_two_exactly(k: i32) -> f64 {
    if k >= -1022 {
        f64::from_bits(((k + 1023) as u64) << 52)
    } else {
        f64::from_bits(1 << (k + 1074))
    }
}

/// Samples per range.
const N: usize = 200_000;

#[test]
fn sine_and_cosine_are_within_one_ulp_from_tiny_to_huge_angles() {
    for xs in [samples(-10.0, 10.0, N), magnitudes(-30, 20, N), magnitudes(20, 1023, N)] {
        check("sin", &xs, 1, sin, f64::sin);
        check("cos", &xs, 1, cos, f64::cos);
    }
    // Near the multiples of π/2, where the reduction cancels.
    let near: Vec<f64> = (1..20_000)
        .flat_map(|k| {
            let m = k as f64 * FRAC_PI_2;
            [m, f64::from_bits(m.to_bits() + 1), f64::from_bits(m.to_bits() - 1)]
        })
        .collect();
    check("sin near kπ/2", &near, 1, sin, f64::sin);
    check("cos near kπ/2", &near, 1, cos, f64::cos);
}

#[test]
fn sine_and_cosine_of_one_reduction_are_those_apart() {
    for x in samples(-1e6, 1e6, 10_000)
        .into_iter()
        .chain(magnitudes(-40, 1000, 10_000))
    {
        let (s, c) = sin_cos(x);
        assert_eq!(
            (s.to_bits(), c.to_bits()),
            (sin(x).to_bits(), cos(x).to_bits()),
            "{x:e}"
        );
    }
}

#[test]
fn sinc_is_the_sine_over_its_angle_and_one_at_zero() {
    // The special case at zero against the general one beside it, and the general one against the quotient.
    assert_eq!(sinc(0.0), 1.0);
    assert_eq!(sinc(-0.0), 1.0);
    for x in [1e-300, 1e-12, -1e-8] {
        assert_eq!(sinc(x), 1.0, "{x}");
    }
    for x in [0.5, -0.5, 2.0, 10.0, -1e5] {
        assert_eq!(sinc(x), sin(x) / x, "{x}");
        assert_eq!(sinc(x), sinc(-x), "{x}");
    }
    assert!(sinc(PI).abs() < 1e-16);
    assert!(sinc(f64::INFINITY).is_nan() && sinc(f64::NAN).is_nan());
}

#[test]
fn the_tangent_is_within_two_ulps() {
    for xs in [samples(-10.0, 10.0, N), magnitudes(-30, 40, N)] {
        check("tan", &xs, 2, tan, f64::tan);
    }
}

#[test]
fn trigonometry_keeps_its_special_values() {
    assert_eq!(sin(0.0).to_bits(), 0.0f64.to_bits());
    assert_eq!(sin(-0.0).to_bits(), (-0.0f64).to_bits());
    assert_eq!(cos(-0.0), 1.0);
    assert!(sin(f64::INFINITY).is_nan() && cos(f64::NEG_INFINITY).is_nan() && tan(f64::NAN).is_nan());
    assert_eq!(sin(FRAC_PI_2), 1.0);
    assert_eq!(cos(PI), -1.0);
    assert!((tan(FRAC_PI_4) - 1.0).abs() <= f64::EPSILON);
    assert_eq!(sin(1e-300), 1e-300);
}

#[test]
fn trigonometry_in_degrees_is_exact_at_every_quarter_turn() {
    let values = [(0.0, 1.0), (1.0, 0.0), (0.0, -1.0), (-1.0, 0.0)];
    for quarters in -8i32..=8 {
        let degrees = f64::from(quarters) * 90.0;
        let (s, c) = sin_cos_degrees(degrees);
        let (es, ec) = values[quarters.rem_euclid(4) as usize];
        assert!(s == es && c == ec, "{degrees}°: ({s}, {c}), expected ({es}, {ec})");
        let tangent = tan_degrees(degrees);
        if quarters % 2 == 0 {
            assert_eq!(tangent, Some(0.0), "{degrees}°");
        } else {
            assert_eq!(tangent, None, "{degrees}°");
        }
    }
}

#[test]
fn trigonometry_in_degrees_is_that_of_the_converted_angle_elsewhere() {
    for degrees in samples(-1000.0, 1000.0, N) {
        let (s, c) = sin_cos_degrees(degrees);
        let (rs, rc) = (degrees.to_radians().sin(), degrees.to_radians().cos());
        // The conversion of a large angle to radians rounds by its magnitude; the reduction in degrees does not.
        let slack = 4.0 * f64::EPSILON * (1.0 + degrees.to_radians().abs());
        assert!(
            (s - rs).abs() <= slack && (c - rc).abs() <= slack,
            "{degrees}°: ({s}, {c}) against ({rs}, {rc})"
        );
        let t = tan_degrees(degrees).expect("a sample off the quarter turns");
        assert!((t - s / c).abs() <= slack * (1.0 + t * t), "{degrees}°: {t}");
    }
    assert!(sin_cos_degrees(f64::INFINITY).0.is_nan() && tan_degrees(f64::NAN).is_some_and(f64::is_nan));
}

#[test]
fn derivatives_of_cos_and_sin_repeat_every_four() {
    let (s, c) = sin_cos(0.7);
    assert_eq!(cos_sin_derivative(0.7, 0), (c, s));
    assert_eq!(cos_sin_derivative(0.7, 1), (-s, c));
    assert_eq!(cos_sin_derivative(0.7, 2), (-c, -s));
    assert_eq!(cos_sin_derivative(0.7, 3), (s, -c));
    assert_eq!(cos_sin_derivative(0.7, 6), cos_sin_derivative(0.7, 2));
}

#[test]
fn the_arctangent_is_within_one_ulp() {
    for xs in [samples(-4.0, 4.0, N), magnitudes(-40, 80, N)] {
        check("atan", &xs, 1, atan, f64::atan);
    }
    assert_eq!(atan(f64::INFINITY), FRAC_PI_2);
    assert_eq!(atan(-0.0).to_bits(), (-0.0f64).to_bits());
    assert!(atan(f64::NAN).is_nan());
    assert_eq!(atan(1.0), FRAC_PI_4);
}

#[test]
fn the_angle_of_a_point_is_within_two_ulps_in_every_quadrant() {
    let ys = samples(-3.0, 3.0, 2_000);
    let xs = magnitudes(-60, 60, 300);
    for &y in &ys {
        for &x in &xs {
            let d = ulps(atan2(y, x), y.atan2(x));
            assert!(d <= 2, "atan2({y:e}, {x:e}): {d} ulps");
            let d = ulps(atan2(x, y), x.atan2(y));
            assert!(d <= 2, "atan2({x:e}, {y:e}): {d} ulps");
        }
    }
    // Subnormal and huge coordinates.
    for (y, x) in [
        (1e-310, 3e-310),
        (-5e-320, 1e-315),
        (1e308, -1.5e308),
        (1e300, 1e-300),
        (1e-300, 1e300),
    ] {
        assert!(ulps(atan2(y, x), y.atan2(x)) <= 2, "atan2({y:e}, {x:e})");
    }
}

#[test]
fn the_angle_of_a_point_on_an_axis_or_at_infinity_is_that_of_ieee() {
    let cases = [
        (0.0, 1.0),
        (-0.0, 1.0),
        (0.0, -1.0),
        (-0.0, -1.0),
        (0.0, 0.0),
        (-0.0, 0.0),
        (0.0, -0.0),
        (-0.0, -0.0),
        (1.0, 0.0),
        (-1.0, -0.0),
        (f64::INFINITY, 1.0),
        (1.0, f64::INFINITY),
        (1.0, f64::NEG_INFINITY),
        (-1.0, f64::NEG_INFINITY),
        (f64::INFINITY, f64::INFINITY),
        (f64::INFINITY, f64::NEG_INFINITY),
        (f64::NEG_INFINITY, f64::NEG_INFINITY),
    ];
    for (y, x) in cases {
        assert_eq!(atan2(y, x).to_bits(), y.atan2(x).to_bits(), "atan2({y}, {x})");
    }
    assert!(atan2(f64::NAN, 1.0).is_nan() && atan2(1.0, f64::NAN).is_nan());
    assert!((atan2(1.0, -1.0) - 3.0 * FRAC_PI_4).abs() <= 2.0 * f64::EPSILON);
}

#[test]
fn arcsine_and_arccosine_are_within_two_ulps() {
    let xs = samples(-1.0, 1.0, N);
    check("asin", &xs, 2, asin, f64::asin);
    check("acos", &xs, 2, acos, f64::acos);
    let near_one: Vec<f64> = (0..2000).map(|k| f64::from_bits(1.0f64.to_bits() - k)).collect();
    check("asin near 1", &near_one, 2, asin, f64::asin);
    check("acos near 1", &near_one, 2, acos, f64::acos);
    assert_eq!(asin(1.0), FRAC_PI_2);
    assert_eq!(acos(-1.0), PI);
    assert_eq!(acos(1.0), 0.0);
    assert!(asin(1.5).is_nan() && acos(-1.0000001).is_nan());
}

#[test]
fn the_inverse_hyperbolic_sine_is_within_two_ulps() {
    // Across every branch: the linear one, the series near 1, the logarithm with its rounding taken back, and that of
    // twice the magnitude; both signs.
    for xs in [
        samples(-4.0, 4.0, N),
        magnitudes(-40, 40, N),
        magnitudes(-30, -20, N),
        magnitudes(25, 31, N),
    ] {
        check("asinh", &xs, 2, asinh, f64::asinh);
    }
    assert_eq!(asinh(0.0).to_bits(), 0.0f64.to_bits());
    assert_eq!(asinh(-0.0).to_bits(), (-0.0f64).to_bits());
    assert_eq!(asinh(f64::INFINITY), f64::INFINITY);
    assert_eq!(asinh(f64::NEG_INFINITY), f64::NEG_INFINITY);
    assert_eq!(asinh(f64::MAX), f64::MAX.asinh());
    assert!(asinh(f64::NAN).is_nan());
    for x in [1e-300, 0.25, 3.0, 1e10] {
        assert_eq!(asinh(-x), -asinh(x), "odd at {x}");
    }
}

#[test]
fn exponentials_are_within_one_ulp() {
    for xs in [samples(-745.0, 709.7, N), samples(-1.0, 1.0, N), magnitudes(-60, 0, N)] {
        check("exp", &xs, 1, exp, f64::exp);
        check("exp2", &xs, 1, exp2, f64::exp2);
    }
    assert_eq!(exp(0.0), 1.0);
    assert_eq!(exp(f64::INFINITY), f64::INFINITY);
    assert_eq!(exp(f64::NEG_INFINITY), 0.0);
    assert_eq!(exp(710.0), f64::INFINITY);
    assert_eq!(exp(-746.0), 0.0);
    assert!(exp(f64::NAN).is_nan());
    assert!((exp(1.0) - E).abs() <= f64::EPSILON * E);
    for k in -1074..=1023 {
        assert_eq!(exp2(k as f64), power_of_two_exactly(k), "2^{k}");
    }
}

#[test]
fn logarithms_are_within_one_ulp() {
    for xs in [
        samples(0.0, 10.0, N),
        magnitudes(-1074, 1023, N).into_iter().map(f64::abs).collect(),
        samples(0.5, 2.0, N),
    ] {
        check("ln", &xs, 1, ln, f64::ln);
        check("log2", &xs, 1, log2, f64::log2);
        // The log10 of the platform (glibc) is itself up to 1.5 ulps off the exact value, e.g. at 1.3034215318370679.
        check("log10", &xs, 2, log10, f64::log10);
    }
    assert_eq!(ln(1.0), 0.0);
    assert_eq!(ln(0.0), f64::NEG_INFINITY);
    assert!(ln(-1.0).is_nan() && ln(f64::NAN).is_nan());
    assert_eq!(ln(f64::INFINITY), f64::INFINITY);
    assert!((ln(E) - 1.0).abs() <= f64::EPSILON);
    for k in -1074..=1023 {
        assert_eq!(log2(power_of_two_exactly(k)), k as f64, "log2 2^{k}");
    }
    for k in 0..=22 {
        assert_eq!(log10(10f64.powi(k)), k as f64, "log10 10^{k}");
    }
}

#[test]
fn powers_are_within_two_ulps_and_exact_where_the_result_is() {
    let bases = samples(0.01, 100.0, 600);
    let exponents = samples(-50.0, 50.0, 600);
    for &x in &bases {
        for &y in &exponents {
            let (ours, theirs) = (pow(x, y), x.powf(y));
            if theirs.is_finite() && theirs != 0.0 {
                assert!(ulps(ours, theirs) <= 2, "pow({x}, {y}): {} ulps", ulps(ours, theirs));
            }
        }
    }
    for k in -22..=22 {
        assert_eq!(pow(10.0, k as f64), 10f64.powi(k), "10^{k}");
    }
    assert_eq!(pow(2.0, 0.5), sqrt(2.0));
    assert_eq!(pow(-2.0, 3.0), -8.0);
    assert!(pow(-2.0, 0.5).is_nan());
    for (x, y) in [
        (0.0, -1.0),
        (-0.0, -1.0),
        (-0.0, -2.0),
        (-0.0, 3.0),
        (f64::NEG_INFINITY, 3.0),
        (f64::NEG_INFINITY, -3.0),
        (-1.0, f64::INFINITY),
        (0.5, f64::NEG_INFINITY),
        (2.0, f64::NEG_INFINITY),
        (f64::NAN, 0.0),
        (1.0, f64::NAN),
        (2.0, 1100.0),
        (2.0, -1100.0),
        (-8.0, 1.0 / 3.0),
    ] {
        let (ours, theirs) = (pow(x, y), x.powf(y));
        assert!(
            ours.to_bits() == theirs.to_bits() || (ours.is_nan() && theirs.is_nan()),
            "pow({x}, {y}): {ours} against {theirs}"
        );
    }
}

#[test]
fn roots_are_correctly_rounded_or_within_one_ulp() {
    assert_eq!(sqrt(4.0), 2.0);
    assert_eq!(sqrt(2.0).to_bits(), std::f64::consts::SQRT_2.to_bits());
    assert!(sqrt(-1.0).is_nan());
    for xs in [magnitudes(-1074, 1023, N), samples(-30.0, 30.0, N)] {
        check("cbrt", &xs, 1, cbrt, f64::cbrt);
    }
    assert_eq!(cbrt(27.0), 3.0);
    assert_eq!(cbrt(-8.0), -2.0);
    assert_eq!(cbrt(-0.0).to_bits(), (-0.0f64).to_bits());
    assert_eq!(cbrt(f64::NEG_INFINITY), f64::NEG_INFINITY);
}
