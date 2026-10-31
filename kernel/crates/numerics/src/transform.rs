//! Similarity transforms: rotation, reflection, uniform scaling and translation.
//!
//! Only similarities, because under them every analytic type stays the same type: a circle stays a circle, a
//! cylinder a cylinder. A non-uniform scaling makes an ellipse of a circle and a surface we do not represent
//! analytically of a sphere; it is therefore no transform but an operation that rebuilds geometry.
//!
//! Comparisons with operators: the Gram matrix of the linear part against the definition of a similarity, the factor of
//! a scale, and the sign of the determinant of a transform that preserves or mirrors.

use crate::accuracy::ANGULAR_RESOLUTION;
use crate::math::sin_cos;
use crate::matrix3::Mat3;
use crate::vector::Vec3;

/// A similarity transform: `p ↦ linear · p + translation`.
///
/// Invariant: `linear` is a rotation or reflection times a uniform scale s > 0, i.e. linearᵀ · linear = s² · I within
/// [`ANGULAR_RESOLUTION`] relative to s². Established by the constructors and kept by [`Transform::then`] and
/// [`Transform::inverse`].
///
/// # Cost
/// 96 bytes, `Copy`, no heap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    linear: Mat3,
    translation: Vec3,
}

impl Transform {
    /// The identity.
    pub const IDENTITY: Transform = Transform {
        linear: Mat3::IDENTITY,
        translation: Vec3::ZERO,
    };

    /// The transform `p ↦ linear · p + translation`.
    ///
    /// # Preconditions
    /// `linear` is a similarity: linearᵀ · linear = s² · I with s > 0, within [`ANGULAR_RESOLUTION`] relative to s².
    pub fn new(linear: Mat3, translation: Vec3) -> Transform {
        let gram = linear.transposed() * linear;
        let s2 = linear.column(0).dot(linear.column(0));
        let similar = s2 > 0.0
            && (0..3).all(|i| {
                (0..3).all(|j| {
                    let expected = if i == j { s2 } else { 0.0 };
                    (gram.values[3 * i + j] - expected).abs() <= ANGULAR_RESOLUTION * s2
                })
            });
        assert!(
            similar,
            "a transform must be a similarity, got the linear part {linear:?}"
        );
        Transform { linear, translation }
    }

    /// The translation by `v`.
    pub fn from_translation(v: Vec3) -> Transform {
        Transform {
            linear: Mat3::IDENTITY,
            translation: v,
        }
    }

    /// The rotation by `angle` (rad, counterclockwise looking against `axis`) about the axis through the origin with
    /// direction `axis`, by Rodrigues' formula.
    ///
    /// # Preconditions
    /// `axis` is not zero.
    pub fn from_rotation(axis: Vec3, angle: f64) -> Transform {
        let Some(k) = axis.normalized() else {
            panic!("the axis of a rotation must not be zero");
        };
        let (s, c) = sin_cos(angle);
        let t = 1.0 - c;
        let linear = Mat3 {
            values: [
                t * k.x * k.x + c,
                t * k.x * k.y - s * k.z,
                t * k.x * k.z + s * k.y,
                t * k.x * k.y + s * k.z,
                t * k.y * k.y + c,
                t * k.y * k.z - s * k.x,
                t * k.x * k.z - s * k.y,
                t * k.y * k.z + s * k.x,
                t * k.z * k.z + c,
            ],
        };
        Transform {
            linear,
            translation: Vec3::ZERO,
        }
    }

    /// The rotation by `angle` (rad, counterclockwise looking against `axis`) about the axis through `point` with
    /// direction `axis`: the rotation about the origin, conjugated by the translation to `point`.
    ///
    /// # Preconditions
    /// `axis` is not zero.
    pub fn from_rotation_about(point: Vec3, axis: Vec3, angle: f64) -> Transform {
        Transform::from_translation(-point)
            .then(&Transform::from_rotation(axis, angle))
            .then(&Transform::from_translation(point))
    }

    /// The uniform scaling by `factor` about the origin. A negative factor is a point reflection.
    ///
    /// # Preconditions
    /// `factor` is finite and not zero.
    pub fn from_scale(factor: f64) -> Transform {
        assert!(
            factor.is_finite() && factor != 0.0,
            "a scaling factor must be finite and not zero, got {factor}"
        );
        Transform {
            linear: Mat3::IDENTITY * factor,
            translation: Vec3::ZERO,
        }
    }

    /// The linear part: rotation or reflection times scale.
    pub fn linear(&self) -> Mat3 {
        self.linear
    }

    /// The translation part.
    pub fn translation(&self) -> Vec3 {
        self.translation
    }

    /// `linear · p + translation`.
    #[inline]
    pub fn apply_point(&self, p: Vec3) -> Vec3 {
        self.linear * p + self.translation
    }

    /// `linear · v`, without translation.
    #[inline]
    pub fn apply_vector(&self, v: Vec3) -> Vec3 {
        self.linear * v
    }

    /// The transformed normal, normalized. For a similarity this is [`Transform::apply_vector`], normalized; under a
    /// reflection the caller flips orientations itself (see [`Transform::is_mirror`]).
    ///
    /// # Preconditions
    /// `n` is not zero.
    pub fn apply_normal(&self, n: Vec3) -> Vec3 {
        match self.apply_vector(n).normalized() {
            Some(m) => m,
            None => panic!("a normal must not be zero"),
        }
    }

    /// True if the determinant of the linear part is negative. Then orientation flips, e.g. the normal of a surface.
    pub fn is_mirror(&self) -> bool {
        self.linear.determinant() < 0.0
    }

    /// The scaling factor s > 0.
    pub fn scale(&self) -> f64 {
        self.linear.column(0).length()
    }

    /// The inverse transform. For a similarity the inverse of the linear part is its transpose divided by s².
    pub fn inverse(&self) -> Transform {
        let c = self.linear.column(0);
        let linear = self.linear.transposed() * (1.0 / c.dot(c));
        Transform {
            linear,
            translation: -(linear * self.translation),
        }
    }

    /// First `self`, then `next`.
    pub fn then(&self, next: &Transform) -> Transform {
        Transform {
            linear: next.linear * self.linear,
            translation: next.linear * self.translation + next.translation,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        a.dist(b) <= 1e-12 * (1.0 + b.length())
    }

    #[test]
    fn rotation_about_z_by_a_quarter_turn() {
        let r = Transform::from_rotation(Vec3::Z, FRAC_PI_2);
        assert!(close(r.apply_point(Vec3::X), Vec3::Y));
        assert!(close(r.apply_vector(Vec3::Y), -Vec3::X));
        assert!(!r.is_mirror());
        assert!((r.scale() - 1.0).abs() <= f64::EPSILON);
    }

    #[test]
    fn rotation_about_an_axis_off_the_origin_keeps_the_axis() {
        let point = Vec3::new(1.0, 2.0, 3.0);
        let r = Transform::from_rotation_about(point, Vec3::Z, FRAC_PI_2);
        assert!(close(r.apply_point(point + Vec3::Z * 5.0), point + Vec3::Z * 5.0));
        assert!(close(r.apply_point(point + Vec3::X), point + Vec3::Y));
        assert!(close(r.apply_vector(Vec3::X), Vec3::Y));
    }

    #[test]
    fn translation_moves_points_but_not_vectors() {
        let t = Transform::from_translation(Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(t.apply_point(Vec3::ZERO), Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(t.apply_vector(Vec3::X), Vec3::X);
    }

    #[test]
    fn scaling_scales_and_a_negative_factor_mirrors() {
        let s = Transform::from_scale(2.0);
        assert_eq!(s.apply_point(Vec3::new(1.0, 1.0, 1.0)), Vec3::new(2.0, 2.0, 2.0));
        assert_eq!(s.scale(), 2.0);
        assert_eq!(s.apply_normal(Vec3::new(0.0, 3.0, 0.0)), Vec3::Y);
        assert!(Transform::from_scale(-1.0).is_mirror());
    }

    #[test]
    fn then_applies_self_first() {
        let r = Transform::from_rotation(Vec3::Z, FRAC_PI_2);
        let t = Transform::from_translation(Vec3::X);
        let p = Vec3::new(1.0, 0.0, 0.0);
        assert!(close(r.then(&t).apply_point(p), t.apply_point(r.apply_point(p))));
        assert!(close(r.then(&t).apply_point(p), Vec3::new(1.0, 1.0, 0.0)));
    }

    #[test]
    fn inverse_undoes() {
        let a = Transform::from_rotation(Vec3::new(1.0, 2.0, 3.0), 0.7)
            .then(&Transform::from_scale(3.0))
            .then(&Transform::from_translation(Vec3::new(5.0, -1.0, 2.0)));
        let p = Vec3::new(0.3, -2.0, 4.0);
        assert!(close(a.inverse().apply_point(a.apply_point(p)), p));
        assert!(close(a.then(&a.inverse()).apply_point(p), p));
    }

    #[test]
    fn new_accepts_a_reflection() {
        let mirror = Mat3::from_rows(Vec3::new(-1.0, 0.0, 0.0), Vec3::Y, Vec3::Z);
        let m = Transform::new(mirror, Vec3::ZERO);
        assert!(m.is_mirror());
        assert_eq!(m.apply_point(Vec3::new(2.0, 1.0, 0.0)), Vec3::new(-2.0, 1.0, 0.0));
    }

    #[test]
    #[should_panic(expected = "similarity")]
    fn non_uniform_scaling_is_a_bug() {
        let stretch = Mat3::from_rows(Vec3::new(2.0, 0.0, 0.0), Vec3::Y, Vec3::Z);
        Transform::new(stretch, Vec3::ZERO);
    }

    #[test]
    #[should_panic(expected = "axis of a rotation")]
    fn rotation_about_zero_is_a_bug() {
        Transform::from_rotation(Vec3::ZERO, 1.0);
    }
}
