//! Rigid motions of the plane that keep its orientation: a rotation about the origin followed by a translation. E.g.
//! the motion that lays a piece of a surface, unrolled into a plane, beside its neighbour, or the motion by which an
//! unrolled band repeats once around.
//!
//! A motion is stored as the cosine and sine of its angle and its shift, not as the angle, so that composing and
//! inverting stay exact up to the rounding of a few products and the angle is only computed where it is asked for.

use std::cmp::Ordering;

use crate::boxes::Box2;
use crate::compare::compare_exact;
use crate::math::{atan2, sin_cos, sqrt};
use crate::matrix3::Mat3;
use crate::transform::Transform;
use crate::vector::{Vec2, Vec3};

/// A rigid motion of the plane that keeps its orientation: p ↦ Rot·p + shift, Rot the rotation by an angle about the
/// origin.
///
/// Invariant: (`cos`, `sin`) is a unit vector within [`crate::ANGULAR_RESOLUTION`]. Established by the constructors and kept by
/// [`Motion2::then`], [`Motion2::inverse`] and [`Motion2::power`], which renormalize.
///
/// # Cost
/// 32 bytes, `Copy`, no heap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motion2 {
    cos: f64,
    sin: f64,
    shift: Vec2,
}

impl Motion2 {
    /// The identity.
    pub const IDENTITY: Motion2 = Motion2 {
        cos: 1.0,
        sin: 0.0,
        shift: Vec2::ZERO,
    };

    /// The rotation by `angle` (rad, counterclockwise) about the origin followed by the translation by `shift`.
    ///
    /// # Parameters
    /// - `angle`: the angle of the rotation, in radians, counterclockwise.
    /// - `shift`: the translation after the rotation, in the units of the plane.
    ///
    /// # Returns
    /// The motion p ↦ Rot(angle)·p + shift.
    ///
    /// # Preconditions
    /// `angle` and `shift` are finite.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// // A quarter turn takes x to y, then the shift moves it by (1, 0).
    /// let m = Motion2::new(FRAC_PI_2, Vec2::new(1.0, 0.0));
    /// assert!(m.apply(Vec2::X).coincides(Vec2::new(1.0, 1.0), 1e-15));
    /// ```
    pub fn new(angle: f64, shift: Vec2) -> Motion2 {
        assert!(
            angle.is_finite() && shift.is_finite(),
            "a motion of the plane has a finite angle and shift, got {angle} and {shift:?}"
        );
        let (sin, cos) = sin_cos(angle);
        Motion2 { cos, sin, shift }
    }

    /// The motion with the rotation that takes the x axis to the unit vector `rotation` and the translation `shift`.
    ///
    /// # Parameters
    /// - `rotation`: the image of the x axis, (cos, sin) of the angle.
    /// - `shift`: the translation after the rotation, in the units of the plane.
    ///
    /// # Returns
    /// The motion p ↦ Rot·p + shift with Rot·x = `rotation`.
    ///
    /// # Preconditions
    /// `rotation` is a unit vector within [`crate::ANGULAR_RESOLUTION`]; `shift` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// // The rotation that takes x to y is a quarter turn: it takes y to −x.
    /// let m = Motion2::from_rotation(Vec2::Y, Vec2::ZERO);
    /// assert!(m.apply(Vec2::Y).coincides(Vec2::new(-1.0, 0.0), 1e-15));
    /// ```
    pub fn from_rotation(rotation: Vec2, shift: Vec2) -> Motion2 {
        assert!(
            rotation.is_unit() && shift.is_finite(),
            "the rotation of a motion of the plane is a unit vector and its shift finite, got {rotation:?} and {shift:?}"
        );
        Motion2 {
            cos: rotation.x,
            sin: rotation.y,
            shift,
        }
    }

    /// The translation by `shift`.
    ///
    /// # Parameters
    /// - `shift`: the translation, in the units of the plane.
    ///
    /// # Returns
    /// The motion p ↦ p + shift.
    ///
    /// # Preconditions
    /// `shift` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// let m = Motion2::translation(Vec2::new(2.0, -1.0));
    /// assert_eq!(m.apply(Vec2::new(1.0, 1.0)), Vec2::new(3.0, 0.0));
    /// ```
    pub fn translation(shift: Vec2) -> Motion2 {
        Motion2::from_rotation(Vec2::X, shift)
    }

    /// The rotation by `angle` (rad, counterclockwise) about `center`: `center` stays where it is.
    ///
    /// # Parameters
    /// - `center`: the fixed point of the rotation.
    /// - `angle`: the angle, in radians, counterclockwise.
    ///
    /// # Returns
    /// The motion p ↦ center + Rot(angle)·(p − center).
    ///
    /// # Preconditions
    /// `center` and `angle` are finite.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::PI;
    ///
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// // A half turn about (1, 0) takes the origin to (2, 0).
    /// let m = Motion2::rotation_about(Vec2::new(1.0, 0.0), PI);
    /// assert!(m.apply(Vec2::ZERO).coincides(Vec2::new(2.0, 0.0), 1e-15));
    /// ```
    pub fn rotation_about(center: Vec2, angle: f64) -> Motion2 {
        let turn = Motion2::new(angle, Vec2::ZERO);
        Motion2::from_rotation(turn.rotation(), center - turn.apply_vector(center))
    }

    /// The motion that takes the points `from` onto the points `to` most closely: the least sum of the squared
    /// distances |M(fromᵢ) − toᵢ|². The rotation turns the covariance of the points about their centroids into a
    /// symmetric one, the translation then takes the centroid onto the centroid.
    ///
    /// # Parameters
    /// - `from`: the points to move.
    /// - `to`: the places they are to reach, one per point of `from`.
    ///
    /// # Returns
    /// The motion, or none if the rotation is undetermined: fewer than two points that differ from their centroid,
    /// so that every angle fits as well (the cross-covariance is zero).
    ///
    /// # Preconditions
    /// `from` and `to` have the same length, at least one, and are finite.
    ///
    /// # Cost
    /// O(points), no allocation.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// // Three points turned by a quarter turn and shifted: the motion is found back exactly.
    /// let m = Motion2::new(FRAC_PI_2, Vec2::new(3.0, 1.0));
    /// let from = [Vec2::ZERO, Vec2::X, Vec2::new(0.0, 2.0)];
    /// let to = from.map(|p| m.apply(p));
    /// let fitted = Motion2::fitted(&from, &to).expect("the points span a direction");
    /// assert!(fitted.apply(Vec2::new(5.0, 5.0)).coincides(m.apply(Vec2::new(5.0, 5.0)), 1e-12));
    /// ```
    pub fn fitted(from: &[Vec2], to: &[Vec2]) -> Option<Motion2> {
        assert!(
            from.len() == to.len() && !from.is_empty(),
            "a motion is fitted to as many places as points, at least one, got {} and {}",
            from.len(),
            to.len()
        );
        let n = from.len() as f64;
        let centroid = |points: &[Vec2]| points.iter().fold(Vec2::ZERO, |sum, &p| sum + p) * (1.0 / n);
        let (a, b) = (centroid(from), centroid(to));
        // The rotation maximizes Σ (Rot·pᵢ) · qᵢ over the centred points: its angle is that of (Σ pᵢ · qᵢ, Σ pᵢ × qᵢ).
        let (mut dot, mut cross) = (0.0, 0.0);
        for (&p, &q) in from.iter().zip(to) {
            let (p, q) = (p - a, q - b);
            dot += p.dot(q);
            cross += p.cross(q);
        }
        let rotation = Vec2::new(dot, cross).normalized()?;
        let turn = Motion2::from_rotation(rotation, Vec2::ZERO);
        Some(Motion2::from_rotation(rotation, b - turn.apply_vector(a)))
    }

    /// The image of the point `p`.
    #[inline]
    pub fn apply(&self, p: Vec2) -> Vec2 {
        self.apply_vector(p) + self.shift
    }

    /// The image of the vector `d`: turned, not shifted.
    #[inline]
    pub fn apply_vector(&self, d: Vec2) -> Vec2 {
        Vec2::new(self.cos * d.x - self.sin * d.y, self.sin * d.x + self.cos * d.y)
    }

    /// The image of the x axis: (cos, sin) of the angle.
    pub fn rotation(&self) -> Vec2 {
        Vec2::new(self.cos, self.sin)
    }

    /// The translation after the rotation: the image of the origin.
    pub fn shift(&self) -> Vec2 {
        self.shift
    }

    /// The angle of the rotation, in (−π, π].
    pub fn angle(&self) -> f64 {
        atan2(self.sin, self.cos)
    }

    /// The point the motion keeps, the centre of its rotation: c with M(c) = c, from (I − Rot)·c = shift. The smaller
    /// the angle, the farther off it lies and the less exactly the motion says where.
    ///
    /// # Returns
    /// None for a motion that does not rotate at all.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// let center = Vec2::new(3.0, -1.0);
    /// let kept = Motion2::rotation_about(center, 0.5).fixed_point().expect("a rotation");
    /// assert!(kept.coincides(center, 1e-14));
    /// assert_eq!(Motion2::translation(Vec2::X).fixed_point(), None);
    /// ```
    pub fn fixed_point(&self) -> Option<Vec2> {
        let (a, b) = (1.0 - self.cos, self.sin);
        // (I − Rot) = [[a, b], [−b, a]]; its determinant a² + b² is 2 − 2 cos of the angle.
        let det = a * a + b * b;
        match compare_exact(det, 0.0, "the determinant of I − Rot, zero only for no rotation at all") {
            Ordering::Greater => {
                let s = self.shift;
                Some(Vec2::new((a * s.x - b * s.y) / det, (b * s.x + a * s.y) / det))
            }
            Ordering::Less | Ordering::Equal => None,
        }
    }

    /// The motion as a rigid motion of space that keeps the plane z = 0: the rotation about the z axis by the angle of
    /// the motion, then its shift within the plane.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_numerics::{Motion2, Vec2, Vec3};
    ///
    /// let m = Motion2::new(FRAC_PI_2, Vec2::new(1.0, 0.0));
    /// let t = m.in_space();
    /// assert!(t.apply_point(Vec3::new(1.0, 0.0, 2.0)).coincides(Vec3::new(1.0, 1.0, 2.0), 1e-15));
    /// assert!(t.is_rigid());
    /// ```
    pub fn in_space(&self) -> Transform {
        let linear = Mat3::from_columns(
            Vec3::new(self.cos, self.sin, 0.0),
            Vec3::new(-self.sin, self.cos, 0.0),
            Vec3::Z,
        );
        Transform::new(linear, self.shift.with_z(0.0))
    }

    /// The motion `self` followed by `next`: p ↦ next(self(p)).
    ///
    /// # Parameters
    /// - `next`: the motion applied after this one.
    ///
    /// # Returns
    /// The composition, with its rotation brought back to unit length.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// let a = Motion2::new(0.3, Vec2::new(1.0, 2.0));
    /// let b = Motion2::new(-1.1, Vec2::new(-4.0, 0.5));
    /// let p = Vec2::new(0.7, -0.2);
    /// assert!(a.then(&b).apply(p).coincides(b.apply(a.apply(p)), 1e-14));
    /// ```
    pub fn then(&self, next: &Motion2) -> Motion2 {
        let rotation = next.apply_vector(self.rotation());
        Motion2::renormalized(rotation, next.apply(self.shift))
    }

    /// The inverse motion: p ↦ Rot⁻¹·(p − shift).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// let m = Motion2::new(2.0, Vec2::new(1.0, -3.0));
    /// let p = Vec2::new(0.4, 5.0);
    /// assert!(m.inverse().apply(m.apply(p)).coincides(p, 1e-14));
    /// ```
    pub fn inverse(&self) -> Motion2 {
        let back = Motion2 {
            cos: self.cos,
            sin: -self.sin,
            shift: Vec2::ZERO,
        };
        Motion2::renormalized(back.rotation(), -back.apply_vector(self.shift))
    }

    /// The motion applied `k` times, its inverse applied −`k` times for a negative `k`, the identity for 0. By
    /// repeated squaring, so that every power is computed by the same sequence of compositions.
    ///
    /// # Parameters
    /// - `k`: how often the motion is applied.
    ///
    /// # Returns
    /// The power Rᵏ.
    ///
    /// # Cost
    /// O(log |k|) compositions.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// // A translation three times is the translation by three times its shift.
    /// let m = Motion2::translation(Vec2::new(2.0, 1.0));
    /// assert!(m.power(3).apply(Vec2::ZERO).coincides(Vec2::new(6.0, 3.0), 1e-14));
    /// assert!(m.power(-2).apply(Vec2::ZERO).coincides(Vec2::new(-4.0, -2.0), 1e-14));
    /// ```
    pub fn power(&self, k: i32) -> Motion2 {
        let mut base = if k < 0 { self.inverse() } else { *self };
        let mut remaining = k.unsigned_abs();
        let mut result = Motion2::IDENTITY;
        while remaining > 0 {
            if remaining & 1 == 1 {
                result = result.then(&base);
            }
            remaining >>= 1;
            if remaining > 0 {
                base = base.then(&base);
            }
        }
        result
    }

    /// The motion conjugated by the reflection in the x axis, m ∘ self ∘ m with m(x, y) = (x, −y): the same motion seen
    /// in the mirrored plane, e.g. of a development that is mirrored before it is placed. The angle changes its sign,
    /// the shift is mirrored.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Motion2, Vec2};
    ///
    /// let m = Motion2::new(0.4, Vec2::new(1.0, 2.0));
    /// let mirror = |p: Vec2| Vec2::new(p.x, -p.y);
    /// let p = Vec2::new(-0.5, 3.0);
    /// assert!(m.mirrored().apply(p).coincides(mirror(m.apply(mirror(p))), 1e-14));
    /// ```
    pub fn mirrored(&self) -> Motion2 {
        Motion2 {
            cos: self.cos,
            sin: -self.sin,
            shift: Vec2::new(self.shift.x, -self.shift.y),
        }
    }

    /// The largest distance between the images of a point of `region` under this motion and under `other`. The
    /// difference of two motions is affine in the point, and the length of an affine map is convex, so its largest
    /// value over a box lies at a corner.
    ///
    /// # Parameters
    /// - `other`: the motion compared with.
    /// - `region`: the points over which they are compared.
    ///
    /// # Returns
    /// max over p in `region` of |self(p) − other(p)|, in the units of the plane.
    ///
    /// # Preconditions
    /// `region` is not empty and finite.
    ///
    /// # Cost
    /// Four evaluations of both motions.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box2, Motion2, Vec2};
    ///
    /// // Two translations differ by their difference everywhere.
    /// let a = Motion2::translation(Vec2::new(1.0, 0.0));
    /// let b = Motion2::translation(Vec2::new(1.0, 0.5));
    /// let region = Box2::new(Vec2::new(-3.0, -3.0), Vec2::new(3.0, 3.0));
    /// assert!((a.deviation_over(&b, &region) - 0.5).abs() < 1e-15);
    /// ```
    pub fn deviation_over(&self, other: &Motion2, region: &Box2) -> f64 {
        let (lo, hi) = (region.min, region.max);
        [lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)]
            .into_iter()
            .map(|p| (self.apply(p) - other.apply(p)).length())
            .fold(0.0, |largest, d| {
                crate::compare::larger_exact(largest, d, "distances as computed, the largest of which is asked for")
            })
    }

    /// The motion with the rotation `rotation`, divided by its length, and the translation `shift`: composing motions
    /// rounds the rotation off the unit circle by a few ulps per step, which this keeps from adding up.
    fn renormalized(rotation: Vec2, shift: Vec2) -> Motion2 {
        let length = sqrt(rotation.dot(rotation));
        Motion2::from_rotation(rotation * (1.0 / length), shift)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    use super::*;

    #[test]
    fn a_rotation_about_a_point_keeps_the_point_and_turns_the_rest() {
        let c = Vec2::new(2.0, -1.0);
        let m = Motion2::rotation_about(c, FRAC_PI_2);
        assert!(m.apply(c).coincides(c, 1e-15));
        assert!(m.apply(c + Vec2::X).coincides(c + Vec2::Y, 1e-15));
        assert!((m.angle() - FRAC_PI_2).abs() < 1e-15);
    }

    #[test]
    fn the_fixed_point_is_the_centre_of_every_rotation() {
        for angle in [1e-4, 0.3, FRAC_PI_2, PI, -PI + 0.01, -0.2] {
            let c = Vec2::new(2.0, -1.0);
            let kept = Motion2::rotation_about(c, angle).fixed_point().expect("a rotation");
            // The error of the shift, a few ulps, over the angle.
            assert!(kept.coincides(c, 1e-14 / angle.abs()), "{angle}: {kept:?}");
        }
        assert_eq!(Motion2::IDENTITY.fixed_point(), None);
        assert_eq!(Motion2::translation(Vec2::new(4.0, 1.0)).fixed_point(), None);
    }

    #[test]
    fn composing_and_inverting_agree_with_applying() {
        let a = Motion2::new(0.7, Vec2::new(1.0, 2.0));
        let b = Motion2::rotation_about(Vec2::new(-3.0, 4.0), -2.2);
        let p = Vec2::new(5.0, -6.0);
        assert!(a.then(&b).apply(p).coincides(b.apply(a.apply(p)), 1e-13));
        assert!(a.then(&a.inverse()).apply(p).coincides(p, 1e-13));
        assert!(a.inverse().then(&a).apply(p).coincides(p, 1e-13));
    }

    #[test]
    fn a_power_is_the_motion_applied_as_often() {
        // The general case, applying the motion k times, against the repeated squaring.
        let m = Motion2::rotation_about(Vec2::new(1.0, 1.0), 0.4).then(&Motion2::translation(Vec2::new(0.1, 0.0)));
        let p = Vec2::new(3.0, 2.0);
        for k in -9i32..=9 {
            let mut q = p;
            for _ in 0..k.unsigned_abs() {
                q = if k < 0 { m.inverse().apply(q) } else { m.apply(q) };
            }
            assert!(m.power(k).apply(p).coincides(q, 1e-12), "k = {k}");
        }
        assert_eq!(m.power(0), Motion2::IDENTITY);
    }

    #[test]
    fn a_rotation_about_a_point_by_a_full_turn_in_parts_comes_back() {
        // Twelve twelfths of a turn are the identity, the rotation kept on the unit circle by the renormalization.
        let m = Motion2::rotation_about(Vec2::new(10.0, 0.0), TAU / 12.0);
        let whole = m.power(12);
        let region = Box2::new(Vec2::new(-100.0, -100.0), Vec2::new(100.0, 100.0));
        assert!(whole.deviation_over(&Motion2::IDENTITY, &region) < 1e-12);
        assert!((m.power(6).angle().abs() - PI).abs() < 1e-14);
    }

    #[test]
    fn a_fitted_motion_is_the_least_squares_motion() {
        // Exact points give the motion back; points with noise give a motion that no small change of angle or shift
        // improves.
        let m = Motion2::new(-1.3, Vec2::new(0.5, 7.0));
        let from = [
            Vec2::new(0.0, 0.0),
            Vec2::new(1.0, 0.0),
            Vec2::new(2.0, 1.0),
            Vec2::new(-1.0, 3.0),
        ];
        let noise = [
            Vec2::new(0.01, 0.0),
            Vec2::new(0.0, -0.02),
            Vec2::new(-0.01, 0.01),
            Vec2::new(0.0, 0.015),
        ];
        let to: Vec<Vec2> = from.iter().zip(noise).map(|(&p, e)| m.apply(p) + e).collect();
        let fitted = Motion2::fitted(&from, &to).expect("the points span the plane");
        let cost = |f: &Motion2| {
            from.iter()
                .zip(&to)
                .map(|(&p, &q)| {
                    let d = f.apply(p) - q;
                    d.dot(d)
                })
                .sum::<f64>()
        };
        let best = cost(&fitted);
        for (da, ds) in [
            (1e-4, Vec2::ZERO),
            (-1e-4, Vec2::ZERO),
            (0.0, Vec2::new(1e-4, 0.0)),
            (0.0, Vec2::new(0.0, -1e-4)),
        ] {
            let nudged = Motion2::new(fitted.angle() + da, fitted.shift() + ds);
            assert!(cost(&nudged) > best, "{da} {ds:?}");
        }
    }

    #[test]
    fn a_fit_to_one_place_has_no_rotation() {
        assert_eq!(Motion2::fitted(&[Vec2::X], &[Vec2::Y]), None);
        assert_eq!(Motion2::fitted(&[Vec2::X, Vec2::X], &[Vec2::Y, Vec2::Y]), None);
    }

    #[test]
    fn the_deviation_of_a_rotation_grows_with_the_lever() {
        // A rotation by a small angle about the origin moves a corner at distance d by about d times the angle.
        let a = Motion2::new(1e-6, Vec2::ZERO);
        let region = Box2::new(Vec2::new(-3.0, -4.0), Vec2::new(3.0, 4.0));
        let d = a.deviation_over(&Motion2::IDENTITY, &region);
        assert!((d - 5e-6).abs() < 1e-12, "{d}");
    }

    #[test]
    fn the_mirrored_motion_is_the_motion_seen_in_a_mirror() {
        let mirror = |p: Vec2| Vec2::new(p.x, -p.y);
        for m in [
            Motion2::new(0.4, Vec2::new(1.0, 2.0)),
            Motion2::rotation_about(Vec2::new(-1.0, 3.0), 2.5),
            Motion2::IDENTITY,
        ] {
            let seen = m.mirrored();
            for p in [Vec2::ZERO, Vec2::new(1.0, -2.0), Vec2::new(-3.0, 0.5)] {
                assert!(seen.apply(p).coincides(mirror(m.apply(mirror(p))), 1e-14));
            }
            assert!((seen.angle() + m.angle()).abs() < 1e-14);
            assert!(
                seen.mirrored()
                    .deviation_over(&m, &Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0)))
                    < 1e-14
            );
        }
    }

    #[test]
    fn in_space_a_motion_moves_the_plane_as_in_the_plane_and_keeps_the_heights() {
        let m = Motion2::new(0.7, Vec2::new(-2.0, 3.0));
        let t = m.in_space();
        for p in [Vec2::ZERO, Vec2::new(1.5, -0.5), Vec2::new(-4.0, 2.0)] {
            let moved = t.apply_point(p.with_z(5.0));
            assert!(moved.coincides(m.apply(p).with_z(5.0), 1e-14), "{p:?}");
        }
        assert!(t.is_rigid() && !t.is_mirror());
        assert!(
            Motion2::IDENTITY
                .in_space()
                .apply_point(Vec3::new(1.0, 2.0, 3.0))
                .coincides(Vec3::new(1.0, 2.0, 3.0), 0.0)
        );
    }
}
