//! Square root and the transcendental functions, from one portable implementation.
//!
//! IEEE 754 does not prescribe correctly rounded `sin`, `cos`, `atan2`, `exp`, `ln` or `pow`, and the math libraries
//! of the platforms deliver different last bits. The kernel therefore takes them from `libm`, a software
//! implementation that computes the same bits natively and in WebAssembly. It costs nothing extra, because these
//! functions are software everywhere.
//!
//! `sqrt` comes from here too, although IEEE 754 prescribes it correctly rounded: this way all functions lie in one
//! place. `libm` is built with its feature `arch`, which takes the instruction of the platform where its instruction
//! set guarantees the correctly rounded result (x86-64 with SSE2, AArch64, WebAssembly) and its correctly rounded
//! software elsewhere; both give the same bits. The software square root costs about three times the instruction, and a
//! square root lies in every length and every projection. The feature substitutes instructions only for operations
//! IEEE 754 prescribes exactly, so it changes no result of the other functions. Where `libm` uses a fused multiply-add
//! internally (in `cbrt`), it is correctly rounded, by software or by the instruction, and therefore identical on
//! every platform; the kernel's own code never fuses.
//!
//! The methods of `f64` for these functions, and for every other transcendental function of `f64` (e.g. `sinh`,
//! `exp_m1`), are forbidden in the kernel by a lint; use these instead, and add a function that is missing here from
//! `libm`.

/// Square root, correctly rounded. NaN for negative arguments.
///
/// # Cost
/// One instruction where the platform has a correctly rounded one, otherwise software, a few nanoseconds.
#[inline]
pub fn sqrt(x: f64) -> f64 {
    libm::sqrt(x)
}

/// Cube root.
#[inline]
pub fn cbrt(x: f64) -> f64 {
    libm::cbrt(x)
}

/// Sine of an angle in radians.
#[inline]
pub fn sin(x: f64) -> f64 {
    libm::sin(x)
}

/// Cosine of an angle in radians.
#[inline]
pub fn cos(x: f64) -> f64 {
    libm::cos(x)
}

/// Sine and cosine of an angle in radians, in one argument reduction.
#[inline]
pub fn sin_cos(x: f64) -> (f64, f64) {
    libm::sincos(x)
}

/// The k-th derivatives of cosine and sine at `x`: (cos⁽ᵏ⁾ x, sin⁽ᵏ⁾ x), repeating every four orders: (cos, sin),
/// (−sin, cos), (−cos, −sin), (sin, −cos). E.g. the derivatives of a point on a circle or an ellipse by its angle.
#[inline]
pub fn cos_sin_derivative(x: f64, k: usize) -> (f64, f64) {
    let (s, c) = sin_cos(x);
    match k % 4 {
        0 => (c, s),
        1 => (-s, c),
        2 => (-c, -s),
        _ => (s, -c),
    }
}

/// Tangent of an angle in radians.
#[inline]
pub fn tan(x: f64) -> f64 {
    libm::tan(x)
}

/// Arcsine in [−π/2, π/2]. NaN outside [−1, 1].
#[inline]
pub fn asin(x: f64) -> f64 {
    libm::asin(x)
}

/// Arccosine in [0, π]. NaN outside [−1, 1].
#[inline]
pub fn acos(x: f64) -> f64 {
    libm::acos(x)
}

/// Arctangent in [−π/2, π/2].
#[inline]
pub fn atan(x: f64) -> f64 {
    libm::atan(x)
}

/// The angle of the point (x, y) in (−π, π], with the quadrant from the signs of both.
#[inline]
pub fn atan2(y: f64, x: f64) -> f64 {
    libm::atan2(y, x)
}

/// e to the power x.
#[inline]
pub fn exp(x: f64) -> f64 {
    libm::exp(x)
}

/// 2 to the power x.
#[inline]
pub fn exp2(x: f64) -> f64 {
    libm::exp2(x)
}

/// Natural logarithm. NaN for negative arguments, −∞ at 0.
#[inline]
pub fn ln(x: f64) -> f64 {
    libm::log(x)
}

/// Logarithm to base 2.
#[inline]
pub fn log2(x: f64) -> f64 {
    libm::log2(x)
}

/// Logarithm to base 10.
#[inline]
pub fn log10(x: f64) -> f64 {
    libm::log10(x)
}

/// `x` to the power `y`. For integer powers multiply out instead: the expansion of `powi` depends on the target.
#[inline]
pub fn pow(x: f64, y: f64) -> f64 {
    libm::pow(x, y)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{E, FRAC_PI_2, FRAC_PI_4, PI};

    use super::*;

    #[test]
    fn sqrt_is_correctly_rounded() {
        assert_eq!(sqrt(4.0), 2.0);
        assert_eq!(sqrt(2.0).to_bits(), std::f64::consts::SQRT_2.to_bits());
        assert!(sqrt(-1.0).is_nan());
        assert_eq!(sqrt(0.0), 0.0);
    }

    #[test]
    fn trigonometry_matches_known_values() {
        assert_eq!(sin(0.0), 0.0);
        assert!((sin(FRAC_PI_2) - 1.0).abs() <= f64::EPSILON);
        assert!((cos(PI) + 1.0).abs() <= f64::EPSILON);
        assert!((tan(FRAC_PI_4) - 1.0).abs() <= 2.0 * f64::EPSILON);
        let (s, c) = sin_cos(0.7);
        assert_eq!(s.to_bits(), sin(0.7).to_bits());
        assert_eq!(c.to_bits(), cos(0.7).to_bits());
        assert!((asin(1.0) - FRAC_PI_2).abs() <= f64::EPSILON);
        assert!((acos(-1.0) - PI).abs() <= f64::EPSILON);
        assert!((atan(1.0) - FRAC_PI_4).abs() <= f64::EPSILON);
    }

    #[test]
    fn derivatives_of_cos_and_sin_repeat_every_four() {
        let (s, c) = sin_cos(0.7);
        assert_eq!(cos_sin_derivative(0.7, 0), (c, s));
        assert_eq!(cos_sin_derivative(0.7, 1), (-s, c));
        assert_eq!(cos_sin_derivative(0.7, 2), (-c, -s));
        assert_eq!(cos_sin_derivative(0.7, 3), (s, -c));
        assert_eq!(cos_sin_derivative(0.7, 6), cos_sin_derivative(0.7, 2));
        let h = 1e-6;
        let (c1, s1) = cos_sin_derivative(0.7, 1);
        assert!(((cos(0.7 + h) - cos(0.7 - h)) / (2.0 * h) - c1).abs() <= 1e-9);
        assert!(((sin(0.7 + h) - sin(0.7 - h)) / (2.0 * h) - s1).abs() <= 1e-9);
    }

    #[test]
    fn atan2_takes_the_quadrant_from_both_signs() {
        assert!((atan2(1.0, -1.0) - 3.0 * FRAC_PI_4).abs() <= 2.0 * f64::EPSILON);
        assert!((atan2(-1.0, -1.0) + 3.0 * FRAC_PI_4).abs() <= 2.0 * f64::EPSILON);
        assert_eq!(atan2(0.0, 1.0), 0.0);
    }

    #[test]
    fn exponentials_and_logarithms() {
        assert!((exp(1.0) - E).abs() <= 2.0 * f64::EPSILON * E);
        assert_eq!(exp2(10.0), 1024.0);
        assert!((ln(E) - 1.0).abs() <= f64::EPSILON);
        assert_eq!(log2(1024.0), 10.0);
        assert_eq!(log10(1000.0), 3.0);
        assert!((pow(2.0, 0.5) - sqrt(2.0)).abs() <= f64::EPSILON);
        assert_eq!(cbrt(27.0), 3.0);
    }
}
