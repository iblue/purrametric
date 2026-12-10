//! Rotation vectors in space: the exponential map from a rotation vector ω (the axis times the angle, right-handed)
//! to its rotation, its inverse (the logarithm of a rotation), and the Jacobians of both, e.g. for a solve whose
//! unknowns turn rigid bodies.
//!
//! With θ = |ω| and [ω]× the matrix of the cross product with ω:
//!
//! - exp(ω) = I + a(θ)·[ω]× + b(θ)·[ω]×², a = sin θ / θ, b = (1 − cos θ) / θ² (Rodrigues' formula);
//! - its left Jacobian J(ω) = I + b(θ)·[ω]× + c(θ)·[ω]×², c = (θ − sin θ) / θ³: a change dω of the rotation vector
//!   turns the rotated frame by the rotation vector J(ω)·dω, d exp(ω) = [J(ω)·dω]× · exp(ω);
//! - the inverse of J, J(ω)⁻¹ = I − ½·[ω]× + d(θ)·[ω]×², d = (1 − (θ/2)·cot(θ/2)) / θ²: the change of the rotation
//!   vector of a rotation that is turned by the small rotation vector δ, d log = J(ω)⁻¹·δ.
//!
//! a and b are taken without cancellation (b = ½·(sinc(θ/2))²); c and d cancel near θ = 0 and are taken from their
//! Taylor series there ([`ROTATION_SERIES_BELOW`]). Every map is regular for θ < π; the logarithm returns the rotation
//! vector with θ ≤ π.
//!
//! Comparisons with operators: θ against [`ROTATION_SERIES_BELOW`], which only chooses between two forms of the same
//! values; and the cosine of the angle of a rotation against 0, which chooses between two ways of reading its axis
//! that are both exact there.

use crate::math::{atan2, sin_cos, sinc, sqrt};
use crate::matrix3::Mat3;
use crate::vector::Vec3;

/// The largest angle θ at which c(θ) = (θ − sin θ) / θ³ and d(θ) = (1 − (θ/2)·cot(θ/2)) / θ² are taken from their
/// Taylor series rather than their closed forms: at 0.1 the closed forms lose about 10⁻¹³ to cancellation (their
/// numerators are of the order θ² against terms of the order 1), and the series, cut after θ⁸, leave a remainder
/// below 10⁻¹⁸. Depends on nothing else.
pub const ROTATION_SERIES_BELOW: f64 = 0.1;

/// The matrix of the cross product with `v`: [v]×·w = v × w.
fn cross_matrix(v: Vec3) -> Mat3 {
    Mat3::from_rows(
        Vec3::new(0.0, -v.z, v.y),
        Vec3::new(v.z, 0.0, -v.x),
        Vec3::new(-v.y, v.x, 0.0),
    )
}

/// I + f·[ω]× + g·[ω]×², the form of every map of this module.
fn rodrigues(omega: Vec3, f: f64, g: f64) -> Mat3 {
    let k = cross_matrix(omega);
    let k2 = k * k;
    let mut values = [0.0; 9];
    for (i, value) in values.iter_mut().enumerate() {
        let identity = if i % 4 == 0 { 1.0 } else { 0.0 };
        *value = identity + f * k.values[i] + g * k2.values[i];
    }
    Mat3 { values }
}

/// c(θ) = (θ − sin θ) / θ³ at `theta` ≥ 0, from its series below [`ROTATION_SERIES_BELOW`].
fn c_of(theta: f64) -> f64 {
    let t2 = theta * theta;
    if theta < ROTATION_SERIES_BELOW {
        // 1/3! − θ²/5! + θ⁴/7! − θ⁶/9! + θ⁸/11!
        return 1.0 / 6.0 - t2 / 120.0 + t2 * t2 / 5040.0 - t2 * t2 * t2 / 362_880.0 + t2 * t2 * t2 * t2 / 39_916_800.0;
    }
    (1.0 - sinc(theta)) / t2
}

/// d(θ) = (1 − (θ/2)·cot(θ/2)) / θ² at `theta` ≥ 0, from its series below [`ROTATION_SERIES_BELOW`].
fn d_of(theta: f64) -> f64 {
    let t2 = theta * theta;
    if theta < ROTATION_SERIES_BELOW {
        // From x·cot x = 1 − x²/3 − x⁴/45 − 2x⁶/945 − x⁸/4725 − 2x¹⁰/93555 at x = θ/2.
        return 1.0 / 12.0
            + t2 / 720.0
            + t2 * t2 / 30_240.0
            + t2 * t2 * t2 / 1_209_600.0
            + t2 * t2 * t2 * t2 / 47_900_160.0;
    }
    let (s, c) = sin_cos(theta / 2.0);
    (1.0 - theta / 2.0 * c / s) / t2
}

impl Mat3 {
    /// The rotation of the rotation vector `omega`: about the axis ω/|ω|, right-handed, by the angle |ω|; the identity
    /// for ω = 0. Exact to rounding for every angle.
    ///
    /// # Cost
    /// O(1): a sine and a cosine, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Mat3, Vec3};
    ///
    /// // A quarter turn about z takes x to y.
    /// let r = Mat3::rotation(Vec3::Z * std::f64::consts::FRAC_PI_2);
    /// assert!((r * Vec3::X).dist(Vec3::Y) < 1e-15);
    /// assert_eq!(Mat3::rotation(Vec3::ZERO), Mat3::IDENTITY);
    /// ```
    pub fn rotation(omega: Vec3) -> Mat3 {
        let theta = omega.length();
        let half = sinc(theta / 2.0);
        rodrigues(omega, sinc(theta), half * half / 2.0)
    }

    /// The left Jacobian J(ω) of [`Mat3::rotation`] at `omega`: a change dω of the rotation vector turns the rotation
    /// by the rotation vector J(ω)·dω, so that a point p fixed in the rotated frame moves by (J(ω)·dω) × (exp(ω)·p).
    /// The identity at ω = 0; regular for |ω| < 2π.
    ///
    /// # Cost
    /// O(1): a sine and a cosine, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Mat3, Vec3};
    ///
    /// // About a fixed axis, the rotation vector adds: J(ω)·ω = ω.
    /// let omega = Vec3::new(0.3, -0.2, 0.9);
    /// assert!((Mat3::rotation_jacobian(omega) * omega).dist(omega) < 1e-15);
    /// ```
    pub fn rotation_jacobian(omega: Vec3) -> Mat3 {
        let theta = omega.length();
        let half = sinc(theta / 2.0);
        rodrigues(omega, half * half / 2.0, c_of(theta))
    }

    /// The inverse of the left Jacobian, J(ω)⁻¹: the change of the rotation vector ω of a rotation that is turned
    /// further by the small rotation vector δ is J(ω)⁻¹·δ.
    ///
    /// # Preconditions
    /// |ω| < 2π, where J is regular; near 2π the inverse grows without bound.
    ///
    /// # Cost
    /// O(1): a sine and a cosine, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Mat3, Vec3};
    ///
    /// let omega = Vec3::new(1.0, 0.5, -0.4);
    /// let back = Mat3::rotation_jacobian_inverse(omega) * (Mat3::rotation_jacobian(omega) * Vec3::X);
    /// assert!(back.dist(Vec3::X) < 1e-14);
    /// ```
    pub fn rotation_jacobian_inverse(omega: Vec3) -> Mat3 {
        let theta = omega.length();
        assert!(
            theta < std::f64::consts::TAU,
            "the Jacobian of a rotation vector is regular below a full turn, got the angle {theta}"
        );
        rodrigues(omega, -0.5, d_of(theta))
    }

    /// The rotation vector of this rotation: the ω with exp(ω) = self and |ω| ≤ π (at a half turn either sense of the
    /// axis). Below a quarter turn from the axial part of the matrix, beyond it from its symmetric part, each where it
    /// tells the axis without cancellation.
    ///
    /// # Preconditions
    /// The matrix is a rotation: orthonormal with determinant 1, within rounding.
    ///
    /// # Cost
    /// O(1): an arctangent and a square root, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Mat3, Vec3};
    ///
    /// let omega = Vec3::new(-0.4, 2.0, 1.1);
    /// assert!(Mat3::rotation(omega).rotation_vector().dist(omega) < 1e-14);
    /// ```
    pub fn rotation_vector(&self) -> Vec3 {
        let v = &self.values;
        // The axial part, (R − Rᵀ)/2 as a vector: sin θ times the axis.
        let axial = Vec3::new(v[7] - v[5], v[2] - v[6], v[3] - v[1]) * 0.5;
        let cosine = (v[0] + v[4] + v[8] - 1.0) / 2.0;
        let theta = atan2(axial.length(), cosine);
        if cosine > 0.0 {
            return axial * (1.0 / sinc(theta));
        }
        // The symmetric part less cos θ on the diagonal is (1 − cos θ)·k·kᵀ: its column of the largest diagonal entry
        // gives the axis without cancellation; its sense is that of the axial part.
        let diagonal = [v[0] - cosine, v[4] - cosine, v[8] - cosine];
        let j = (0..3).fold(0, |best, i| if diagonal[i] > diagonal[best] { i } else { best });
        let column = Vec3::new(
            (v[j] + v[3 * j]) / 2.0,
            (v[3 + j] + v[3 * j + 1]) / 2.0,
            (v[6 + j] + v[3 * j + 2]) / 2.0,
        );
        let column = match j {
            0 => Vec3::new(diagonal[0], column.y, column.z),
            1 => Vec3::new(column.x, diagonal[1], column.z),
            _ => Vec3::new(column.x, column.y, diagonal[2]),
        };
        let axis = column * (1.0 / sqrt(diagonal[j] * (1.0 - cosine)));
        let axis = if axis.dot(axial) < 0.0 { -axis } else { axis };
        axis * theta
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ROUNDING: f64 = 1e-14;

    fn close(a: &Mat3, b: &Mat3, tol: f64) -> bool {
        a.values.iter().zip(&b.values).all(|(x, y)| (x - y).abs() <= tol)
    }

    #[test]
    fn a_rotation_is_orthonormal_proper_and_turns_about_its_axis() {
        for omega in [
            Vec3::new(0.3, -0.2, 0.9),
            Vec3::new(2.5, 1.0, -0.5),
            Vec3::new(1e-9, 0.0, 2e-9),
        ] {
            let r = Mat3::rotation(omega);
            assert!(close(&(r * r.transposed()), &Mat3::IDENTITY, ROUNDING));
            assert!((r.determinant() - 1.0).abs() < ROUNDING);
            assert!((r * omega).dist(omega) < ROUNDING, "the axis stays");
        }
        let quarter = Mat3::rotation(Vec3::Z * std::f64::consts::FRAC_PI_2);
        assert!((quarter * Vec3::X).dist(Vec3::Y) < ROUNDING);
    }

    #[test]
    fn the_jacobian_is_that_of_the_rotation_against_central_differences() {
        let h = 1e-6;
        for omega in [
            Vec3::new(0.3, -0.2, 0.9),
            Vec3::new(0.05, 0.01, -0.02),
            Vec3::new(2.0, -1.5, 0.7),
        ] {
            let r = Mat3::rotation(omega);
            let j = Mat3::rotation_jacobian(omega);
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                let plus = Mat3::rotation(omega + axis * h);
                let minus = Mat3::rotation(omega - axis * h);
                // dR·Rᵀ = [J·dω]×: compare its axial part with J·eₖ.
                let mut d = [0.0; 9];
                for i in 0..9 {
                    d[i] = (plus.values[i] - minus.values[i]) / (2.0 * h);
                }
                let spin = Mat3 { values: d } * r.transposed();
                let turned = Vec3::new(spin.values[7], spin.values[2], spin.values[3]);
                assert!(turned.dist(j * axis) < 1e-8, "{omega:?} {axis:?}");
            }
        }
    }

    #[test]
    fn the_series_near_zero_continue_the_closed_forms() {
        // At the threshold both forms agree within what the closed form loses to cancellation.
        let at = ROTATION_SERIES_BELOW;
        let below = at * (1.0 - 1e-12);
        let closed_c = (1.0 - sinc(at)) / (at * at);
        assert!((c_of(below) - closed_c).abs() < 1e-12);
        let (s, c) = sin_cos(at / 2.0);
        let closed_d = (1.0 - at / 2.0 * c / s) / (at * at);
        assert!((d_of(below) - closed_d).abs() < 1e-12);
        // At 0 the series give the limits 1/6 and 1/12.
        assert_eq!(c_of(0.0), 1.0 / 6.0);
        assert_eq!(d_of(0.0), 1.0 / 12.0);
        assert_eq!(Mat3::rotation_jacobian(Vec3::ZERO), Mat3::IDENTITY);
    }

    #[test]
    fn the_inverse_jacobian_inverts_the_jacobian() {
        for omega in [
            Vec3::new(0.3, -0.2, 0.9),
            Vec3::new(0.01, 0.02, 0.0),
            Vec3::new(2.9, 0.1, 0.0),
        ] {
            let product = Mat3::rotation_jacobian_inverse(omega) * Mat3::rotation_jacobian(omega);
            assert!(close(&product, &Mat3::IDENTITY, 1e-12), "{omega:?}");
        }
    }

    #[test]
    fn the_rotation_vector_inverts_the_rotation_up_to_a_half_turn() {
        for omega in [
            Vec3::new(0.3, -0.2, 0.9),
            Vec3::new(1e-10, -3e-10, 0.0),
            Vec3::new(2.5, 1.0, -0.5),
            Vec3::new(0.0, 0.0, 3.1),
            Vec3::new(-1.7, 1.7, 1.7),
        ] {
            let back = Mat3::rotation(omega).rotation_vector();
            assert!(back.dist(omega) < 1e-12, "{omega:?} gave {back:?}");
        }
        assert_eq!(Mat3::IDENTITY.rotation_vector(), Vec3::ZERO);
        let half = Mat3::rotation(Vec3::X * std::f64::consts::PI).rotation_vector();
        assert!((half.length() - std::f64::consts::PI).abs() < 1e-12 && half.cross(Vec3::X).length() < 1e-12);
    }

    #[test]
    fn the_derivative_of_the_rotation_vector_is_the_inverse_jacobian() {
        let omega = Vec3::new(0.7, -0.4, 1.2);
        let r = Mat3::rotation(omega);
        let h = 1e-6;
        for delta in [Vec3::X, Vec3::Y, Vec3::Z] {
            let plus = (Mat3::rotation(delta * h) * r).rotation_vector();
            let minus = (Mat3::rotation(delta * -h) * r).rotation_vector();
            let derivative = (plus - minus) * (1.0 / (2.0 * h));
            assert!(derivative.dist(Mat3::rotation_jacobian_inverse(omega) * delta) < 1e-8);
        }
    }

    #[test]
    #[should_panic(expected = "below a full turn")]
    fn the_inverse_jacobian_needs_less_than_a_full_turn() {
        let _ = Mat3::rotation_jacobian_inverse(Vec3::Z * 7.0);
    }
}
