//! Integrals in closed form of what the geometry would otherwise integrate by quadrature ([`crate::Quadrature`]): the
//! same value to the rounding, at the cost of a few elementary functions.

use crate::math::{asinh, sqrt};

/// ∫ √((a + b·t)² + k²) dt over [t0, t1], signed (negative for t1 < t0): the length of a curve whose speed is the
/// hypotenuse of a leg linear in its parameter and a constant one, e.g. a straight line in the parameter plane of a cone,
/// whose speed is √((Δu·ρ(v))² + Δv²) with the radius ρ linear along the line.
///
/// With x = a + b·t and s = √(x² + k²) the antiderivative is (x·s + k²·asinh(x / k)) / (2b). Its difference between
/// x₀ and x₁ of one sign is written so that the factor x₁ − x₀ = b·(t1 − t0) comes out exactly and nothing cancels:
/// ½·Δt·(x₀ + x₁)·(x₀² + x₁² + k²) / (x₀·s₀ + x₁·s₁) + ½·k²·asinh(b·w) / b with w = Δt·(x₀ + x₁) / (x₁·s₀ + x₀·s₁),
/// which tends to ½·k²·w as b goes to 0 (from the identities x₁s₁ − x₀s₀ = (x₁² − x₀²)(x₁² + x₀² + k²) / (x₁s₁ + x₀s₀)
/// and asinh(x₁/k) − asinh(x₀/k) = asinh((x₁² − x₀²) / (x₁s₀ + x₀s₁))). A range over which x changes sign is split
/// where it vanishes; b = 0, a constant leg, gives the constant speed times the range.
///
/// # Preconditions
/// The arguments are finite.
///
/// # Cost
/// Two square roots, an inverse hyperbolic sine and a few divisions per piece, at most two pieces.
///
/// # Examples
/// ```
/// use pm_numerics::hypotenuse_integral;
///
/// // A constant leg alone: the speed |k| times the range; a linear leg alone: the area under |a + b·t|.
/// assert_eq!(hypotenuse_integral(0.0, 0.0, 3.0, 1.0, 3.0), 6.0);
/// assert!((hypotenuse_integral(-1.0, 1.0, 0.0, 0.0, 2.0) - 1.0).abs() < 1e-15);
/// // ∫₀¹ √(t² + 1) dt = (√2 + asinh 1) / 2.
/// let exact = (2f64.sqrt() + 1f64.asinh()) / 2.0;
/// assert!((hypotenuse_integral(0.0, 1.0, 1.0, 0.0, 1.0) - exact).abs() < 1e-15);
/// ```
pub fn hypotenuse_integral(a: f64, b: f64, k: f64, t0: f64, t1: f64) -> f64 {
    assert!(
        [a, b, k, t0, t1].iter().all(|x| x.is_finite()),
        "the integral of a hypotenuse takes finite legs and ends, got {a}, {b}, {k} over [{t0}, {t1}]"
    );
    if b == 0.0 {
        return sqrt(a * a + k * k) * (t1 - t0);
    }
    let (x0, x1) = (a + b * t0, a + b * t1);
    if (x0 < 0.0 && x1 > 0.0) || (x0 > 0.0 && x1 < 0.0) {
        // Where x vanishes, t = −a / b.
        let middle = -a / b;
        return one_side(x0, 0.0, b, k, middle - t0) + one_side(0.0, x1, b, k, t1 - middle);
    }
    one_side(x0, x1, b, k, t1 - t0)
}

/// [`hypotenuse_integral`] over a piece of the length `dt` on which x runs from `x0` to `x1`, both of one sign or 0,
/// with b ≠ 0.
fn one_side(x0: f64, x1: f64, b: f64, k: f64, dt: f64) -> f64 {
    if dt == 0.0 {
        return 0.0;
    }
    // The integrand depends on x² alone: a piece below 0 is its mirror image above.
    let (x0, x1, b) = if x0 + x1 < 0.0 { (-x0, -x1, -b) } else { (x0, x1, b) };
    let kk = k * k;
    let (s0, s1) = (sqrt(x0 * x0 + kk), sqrt(x1 * x1 + kk));
    let sum = x0 + x1;
    let first = dt * sum * (x0 * x0 + x1 * x1 + kk) / (x0 * s0 + x1 * s1);
    // Without a constant leg the second term is none; with one, x₁s₀ + x₀s₁ is positive.
    let second = if kk == 0.0 {
        0.0
    } else {
        let w = dt * sum / (x1 * s0 + x0 * s1);
        kk * (asinh(b * w) / b)
    };
    (first + second) / 2.0
}

#[cfg(test)]
mod tests {
    #![allow(
        clippy::disallowed_methods,
        reason = "the math library of the platform for the exact values of the references"
    )]

    use super::*;
    use crate::Quadrature;

    /// The integral by quadrature, signed, to a target far below the agreement asked for.
    fn by_quadrature(a: f64, b: f64, k: f64, t0: f64, t1: f64) -> f64 {
        let f = |t: f64| ((a + b * t).powi(2) + k * k).sqrt();
        let (lo, hi, sign) = if t0 <= t1 { (t0, t1, 1.0) } else { (t1, t0, -1.0) };
        sign * Quadrature::integrate(f, lo, hi, 1e-14).expect("a smooth integrand converges")
    }

    #[test]
    fn the_integral_of_a_hypotenuse_is_that_of_the_quadrature() {
        // One sign, a change of sign inside, a slope that nearly vanishes, a constant leg of 0, a reversed range.
        let cases = [
            (2.0, 0.5, 1.0, 0.0, 3.0),
            (-1.0, 0.8, 0.3, 0.0, 4.0),
            (1.5, -3.0, 2.0, -1.0, 2.0),
            (5.0, 1e-9, 0.7, 0.0, 10.0),
            (0.5, 2.0, 0.0, -2.0, 1.0),
            (2.0, 0.5, 1.0, 3.0, 0.0),
        ];
        for (a, b, k, t0, t1) in cases {
            let closed = hypotenuse_integral(a, b, k, t0, t1);
            let quadrature = by_quadrature(a, b, k, t0, t1);
            assert!(
                (closed - quadrature).abs() <= 1e-12 * quadrature.abs().max(1.0),
                "({a}, {b}, {k}) over [{t0}, {t1}]: {closed} against {quadrature}"
            );
        }
    }

    #[test]
    fn a_slope_of_zero_is_the_constant_speed_and_a_tiny_one_tends_to_it() {
        let (a, k, t0, t1) = (3.0, 4.0, 0.0, 2.0);
        assert_eq!(hypotenuse_integral(a, 0.0, k, t0, t1), 10.0);
        let near = hypotenuse_integral(a, 1e-300, k, t0, t1);
        assert!((near - 10.0).abs() < 1e-14, "{near}");
    }
}
