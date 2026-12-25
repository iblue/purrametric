//! Similarity transforms: rotation, reflection, uniform scaling and translation.
//!
//! Only similarities, because under them every analytic type stays the same type: a circle stays a circle, a
//! cylinder a cylinder. A non-uniform scaling makes an ellipse of a circle and a surface we do not represent
//! analytically of a sphere; it is therefore no transform but an operation that rebuilds geometry.
//!
//! Comparisons with operators: the Gram matrix of the linear part against the definition of a similarity, the factor of
//! a scale, and the sign of the determinant of a transform that preserves or mirrors. The scale of a rigid motion is
//! measured and compared with its tolerance.

use crate::accuracy::{ANGULAR_RESOLUTION, LINEAR_RESOLUTION, PARAMETER_RESOLUTION, total_order_key};
use crate::compare::{Comparison, classify, compare_with_tolerance};
use crate::math::{atan2, sin_cos};
use crate::matrix3::Mat3;
use crate::range::{Range, dot_of_ranges};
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

    /// The rotation about `centre` by the smallest angle that turns the direction `from` to the direction `to`. It is
    /// the same rotation as [`crate::Jet3::similarity_onto`] takes, in one of its two ways:
    ///
    /// - about the axis `about`, where `from` and `to` lie in the plane across it: by the signed angle atan2(`about` ·
    ///   (`from` × `to`), `from` · `to`), which passes a half turn like any other angle, so that two directions against
    ///   each other turn by a half turn about `about`;
    /// - without an axis, about the axis `from` × `to`; where the two are parallel within [`ANGULAR_RESOLUTION`] (their
    ///   cross product is shorter than it) there is no such axis: the identity if they point the same way, a half turn
    ///   about an axis across them if they point against each other.
    ///
    /// # Parameters
    /// - `centre`: the point that stays.
    /// - `from`: the direction to turn.
    /// - `to`: the direction it is turned to.
    /// - `about`: the unit vector of the axis about which the directions turn, or none.
    ///
    /// # Preconditions
    /// `from` and `to` are unit vectors; `about` is a unit vector, and `from` and `to` lie in the plane across it within
    /// the tolerance of their place.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// // The turn from x to y about the point (1, 0, 0) carries the point (2, 0, 0) to (1, 1, 0).
    /// let turn = Transform::from_turn_between(Vec3::new(1.0, 0.0, 0.0), Vec3::X, Vec3::Y, None);
    /// assert!(turn.apply_point(Vec3::new(2.0, 0.0, 0.0)).dist(Vec3::new(1.0, 1.0, 0.0)) < 1e-12);
    /// assert!(turn.apply_vector(Vec3::X).dist(Vec3::Y) < 1e-12);
    /// // From x to −x in the plane across z the half turn is about z: y goes to −y, as the limit of the turns from x to
    /// // directions that come near −x on either side.
    /// let half = Transform::from_turn_between(Vec3::ZERO, Vec3::X, -Vec3::X, Some(Vec3::Z));
    /// assert!(half.apply_vector(Vec3::Y).dist(-Vec3::Y) < 1e-12);
    /// ```
    pub fn from_turn_between(centre: Vec3, from: Vec3, to: Vec3, about: Option<Vec3>) -> Transform {
        assert!(
            from.is_unit() && to.is_unit(),
            "directions are turned as unit vectors, got {from:?} and {to:?}"
        );
        if let Some(axis) = about {
            assert!(axis.is_unit(), "a turn about an axis takes a unit vector, got {axis:?}");
            return Transform::from_rotation_about(centre, axis, from.angle_about(to, axis));
        }
        let axis = from.cross(to);
        if let Some(unit) = axis.normalized()
            && classify(axis.length(), ANGULAR_RESOLUTION) == Comparison::Greater
        {
            return Transform::from_rotation_about(centre, unit, atan2(axis.length(), from.dot(to)));
        }
        // Parallel: the dot product of two parallel unit vectors is ±1, far from zero.
        match classify(from.dot(to), ANGULAR_RESOLUTION) {
            Comparison::Greater => Transform::IDENTITY,
            Comparison::Less | Comparison::Within => {
                Transform::from_rotation_about(centre, from.any_perpendicular(), std::f64::consts::PI)
            }
        }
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

    /// The uniform scaling by `factor` about `centre`: p ↦ centre + factor · (p − centre); `centre` stays where it is.
    ///
    /// # Preconditions
    /// `factor` is finite and not zero; `centre` is finite.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// let t = Transform::from_scale_about(Vec3::new(1.0, 2.0, 0.0), 3.0);
    /// assert_eq!(t.apply_point(Vec3::new(1.0, 2.0, 0.0)), Vec3::new(1.0, 2.0, 0.0));
    /// assert_eq!(t.apply_point(Vec3::new(2.0, 2.0, 0.0)), Vec3::new(4.0, 2.0, 0.0));
    /// ```
    pub fn from_scale_about(centre: Vec3, factor: f64) -> Transform {
        Transform::from_translation(-centre)
            .then(&Transform::from_scale(factor))
            .then(&Transform::from_translation(centre))
    }

    /// The similarity that takes the segment `from` onto the segment `to`, start onto start and end onto end: turned
    /// from the one direction to the other as by [`Transform::from_turn_between`] and scaled by the ratio of their
    /// lengths. E.g. where a curve goes whose ends are moved.
    ///
    /// # Parameters
    /// - `from`, `to`: the segments, each from its start to its end.
    /// - `about`: the unit vector of the axis about which the directions turn, or none.
    ///
    /// # Returns
    /// The similarity; none where one of the segments is as short as a point within [`LINEAR_RESOLUTION`].
    ///
    /// # Preconditions
    /// `about` is a unit vector, and both segments lie in planes across it.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// let from = [Vec3::ZERO, Vec3::X * 2.0];
    /// let to = [Vec3::new(5.0, 1.0, 0.0), Vec3::new(5.0, 5.0, 0.0)];
    /// let t = Transform::from_segment_onto(from, to, Some(Vec3::Z)).expect("both have a length");
    /// assert!(t.apply_point(from[0]).dist(to[0]) < 1e-12);
    /// assert!(t.apply_point(from[1]).dist(to[1]) < 1e-12);
    /// // What lay 1 to the left of the start lies 2 to the left of it, as the segment is twice as long.
    /// assert!(t.apply_point(Vec3::Y).dist(Vec3::new(3.0, 1.0, 0.0)) < 1e-12);
    /// assert!(Transform::from_segment_onto(from, [to[0], to[0]], None).is_none());
    /// ```
    pub fn from_segment_onto(from: [Vec3; 2], to: [Vec3; 2], about: Option<Vec3>) -> Option<Transform> {
        let direction = |[a, b]: [Vec3; 2]| {
            let length = a.dist(b);
            let has_length = classify(length, LINEAR_RESOLUTION) == Comparison::Greater;
            has_length.then(|| ((b - a) * (1.0 / length), length))
        };
        let ((from_along, from_length), (to_along, to_length)) = (direction(from)?, direction(to)?);
        Some(
            Transform::from_turn_between(from[0], from_along, to_along, about)
                .then(&Transform::from_scale_about(from[0], to_length / from_length))
                .then(&Transform::from_translation(to[0] - from[0])),
        )
    }

    /// The reflection in the plane through `point` with the normal `normal`: p ↦ p − 2 ((p − point) · n) n for the
    /// unit normal n, the Householder matrix I − 2 n nᵀ as the linear part. Applied twice it is the identity. For a
    /// normal along an axis of the world the linear part is exact: a diagonal of 1 and one −1.
    ///
    /// # Parameters
    /// - `point`: a point of the mirror plane, in model units; it stays where it is.
    /// - `normal`: the normal of the mirror plane, of any length and either sense: both senses give the same
    ///   reflection.
    ///
    /// # Returns
    /// The reflection, a rigid motion that mirrors ([`Transform::is_mirror`]).
    ///
    /// # Preconditions
    /// `normal` is not zero.
    ///
    /// # Cost
    /// O(1), one square root.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// // The plane x = 1: a point two to its right lands two to its left, a point of the plane stays.
    /// let mirror = Transform::from_reflection(Vec3::new(1.0, 0.0, 0.0), Vec3::X);
    /// assert_eq!(mirror.apply_point(Vec3::new(3.0, 4.0, 5.0)), Vec3::new(-1.0, 4.0, 5.0));
    /// assert_eq!(mirror.apply_point(Vec3::new(1.0, 7.0, 0.0)), Vec3::new(1.0, 7.0, 0.0));
    /// assert!(mirror.is_mirror());
    /// ```
    pub fn from_reflection(point: Vec3, normal: Vec3) -> Transform {
        let Some(n) = normal.normalized() else {
            panic!("the normal of a mirror plane must not be zero");
        };
        // Each row is the axis less twice its part along the normal: a product of zero leaves the entry exactly as
        // the identity has it.
        let row = |axis: Vec3, along: f64| axis - n * (2.0 * along);
        Transform {
            linear: Mat3::from_rows(row(Vec3::X, n.x), row(Vec3::Y, n.y), row(Vec3::Z, n.z)),
            translation: n * (2.0 * point.dot(n)),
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

    /// A key that orders transforms totally and is equal exactly for the transforms equal bit for bit: the key of
    /// [`total_order_key`] of every entry of the linear part, row by row, and of the translation. For an ordered map
    /// of results that hold for one transform exactly, e.g. those of a pair of bodies at a relative motion.
    ///
    /// # Returns
    /// Twelve keys: the nine of the linear part, then those of x, y and z of the translation.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// let t = Transform::from_translation(Vec3::new(1.0, 2.0, 3.0));
    /// assert_eq!(t.total_order_key(), t.then(&Transform::IDENTITY).total_order_key());
    /// // Two motions that differ in the last bit of one entry have different keys.
    /// let near = Transform::from_translation(Vec3::new(1.0, 2.0, f64::from_bits(3.0f64.to_bits() + 1)));
    /// assert_ne!(t.total_order_key(), near.total_order_key());
    /// ```
    pub fn total_order_key(&self) -> [i64; 12] {
        let t = self.translation;
        let mut key = [0; 12];
        for (k, x) in key.iter_mut().zip(self.linear.values.iter().chain(&[t.x, t.y, t.z])) {
            *k = total_order_key(*x);
        }
        key
    }

    /// `linear · p + translation`.
    #[inline]
    pub fn apply_point(&self, p: Vec3) -> Vec3 {
        self.linear * p + self.translation
    }

    /// Enclose [`Transform::apply_point`] over three coordinate ranges.
    /// All arithmetic rounds outwards, including the translation.
    ///
    /// # Parameters
    /// - `point` encloses the original x, y and z coordinates.
    ///
    /// # Returns
    /// A box enclosing every transformed point in the input box.
    ///
    /// # Preconditions
    /// The coordinates are finite.
    ///
    /// # Cost
    /// Three dot products over ranges and three additions.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Range, Transform, Vec3};
    ///
    /// let shift = Transform::from_translation(Vec3::X);
    /// let input = [Range::new(1.0, 2.0), Range::point(0.0), Range::point(0.0)];
    /// let [x, _, _] = shift.apply_point_over(input);
    /// // Translating one unit along x moves both ends.
    /// assert!(x.lo() <= 2.0 && x.hi() >= 3.0 && x.lo() > 1.0);
    /// ```
    pub fn apply_point_over(&self, point: [Range; 3]) -> [Range; 3] {
        std::array::from_fn(|i| {
            dot_of_ranges(Range::coordinates_of(self.linear.row(i)), point)
                .plus(Range::point(self.translation.component(i)))
        })
    }

    /// `linear · v`, without translation.
    #[inline]
    pub fn apply_vector(&self, v: Vec3) -> Vec3 {
        self.linear * v
    }

    /// The factor by which the transform multiplies every length: its scale s ([`Transform::scale`]), and exactly 1 for
    /// a rigid motion ([`Transform::is_rigid`]), whose scale differs from 1 only by the rounding of its matrix. What
    /// the image of a curve or a surface multiplies by its scale (a radius, a parameter that is a length) is multiplied
    /// by this factor, so that a rigid motion keeps it bit for bit.
    ///
    /// # Cost
    /// O(1), one square root.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// assert_eq!(Transform::from_rotation(Vec3::Z, 0.3).length_factor(), 1.0);
    /// assert_eq!(Transform::from_scale(-2.5).length_factor(), 2.5);
    /// ```
    pub fn length_factor(&self) -> f64 {
        if self.is_rigid() { 1.0 } else { self.scale() }
    }

    /// The image of the direction `v` under the orthogonal part Q of the transform, the linear part divided by its
    /// [`Transform::length_factor`]: a unit vector stays a unit vector, and a rigid motion gives
    /// [`Transform::apply_vector`] exactly. E.g. the axes of a frame and the direction of a line.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// assert_eq!(Transform::from_scale(4.0).apply_direction(Vec3::X), Vec3::X);
    /// assert_eq!(Transform::from_scale(-4.0).apply_direction(Vec3::X), -Vec3::X);
    /// ```
    pub fn apply_direction(&self, v: Vec3) -> Vec3 {
        self.apply_vector(v) * (1.0 / self.length_factor())
    }

    /// True if the determinant of the linear part is negative. Then orientation flips, e.g. the normal of a surface.
    pub fn is_mirror(&self) -> bool {
        self.linear.determinant() < 0.0
    }

    /// The scaling factor s > 0.
    pub fn scale(&self) -> f64 {
        self.linear.column(0).length()
    }

    /// True if the transform is a rigid motion, a rotation or a reflection with a translation: its scale is 1 within
    /// [`PARAMETER_RESOLUTION`]. Only a rigid motion keeps the lengths that the parameters of the geometry are, so
    /// only it carries a curve or a surface into one with the same parametrization.
    ///
    /// # Returns
    /// Whether lengths stay; a reflection is rigid.
    ///
    /// # Cost
    /// O(1), one square root.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// assert!(Transform::from_rotation(Vec3::Z, 0.3).is_rigid());
    /// assert!(Transform::from_reflection(Vec3::ZERO, Vec3::X).is_rigid());
    /// // A scaling changes every length.
    /// assert!(!Transform::from_scale(2.0).is_rigid());
    /// ```
    pub fn is_rigid(&self) -> bool {
        compare_with_tolerance(self.scale(), 1.0, PARAMETER_RESOLUTION) == Comparison::Within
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

    /// The power Tᵏ: T applied k times, its inverse −k times for a negative k, the identity for 0.
    ///
    /// # Cost
    /// O(log |k|) compositions.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// // A translation three times is the translation by three times its shift.
    /// let t = Transform::from_translation(Vec3::new(2.0, 1.0, 0.0));
    /// assert!(t.power(3).apply_point(Vec3::ZERO).dist(Vec3::new(6.0, 3.0, 0.0)) < 1e-14);
    /// assert!(t.power(-2).apply_point(Vec3::ZERO).dist(Vec3::new(-4.0, -2.0, 0.0)) < 1e-14);
    /// ```
    pub fn power(&self, k: i32) -> Transform {
        let mut base = if k < 0 { self.inverse() } else { *self };
        let mut remaining = k.unsigned_abs();
        let mut result = Transform::IDENTITY;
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
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;

    #[test]
    fn the_image_over_coordinate_ranges_encloses_the_images_of_the_corners() {
        let turns = Transform::from_rotation_about(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, 0.7);
        let box3 = crate::Box3::new(Vec3::new(-1.0, 2.0, 3.0), Vec3::new(1.0, 4.0, 5.0));
        for motion in [Transform::IDENTITY, turns, turns.then(&Transform::from_scale(-2.0))] {
            for b in [box3, crate::Box3::from_point(box3.center())] {
                let over = motion.apply_point_over(std::array::from_fn(|i| {
                    Range::new(b.min.component(i), b.max.component(i))
                }));
                for p in b.corners() {
                    let mapped = motion.apply_point(p);
                    for (i, bound) in over.iter().enumerate() {
                        assert!(bound.lo() <= mapped.component(i) && mapped.component(i) <= bound.hi());
                    }
                }
            }
        }
    }

    #[test]
    fn the_key_of_a_transform_tells_transforms_apart_by_their_bits() {
        let t = Transform::from_rotation_about(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, 0.7);
        assert_eq!(t.total_order_key(), t.total_order_key());
        assert_ne!(t.total_order_key(), Transform::IDENTITY.total_order_key());
        // Every entry counts: the identity against a translation along z only and a turn about z only.
        assert_ne!(
            Transform::from_translation(Vec3::Z).total_order_key(),
            Transform::IDENTITY.total_order_key()
        );
        assert_ne!(
            Transform::from_rotation(Vec3::Z, 1e-300).total_order_key(),
            Transform::IDENTITY.total_order_key()
        );
        // Zero and minus zero are different bits.
        let minus_zero = Transform::from_translation(Vec3::new(-0.0, 0.0, 0.0));
        assert_ne!(minus_zero.total_order_key(), Transform::IDENTITY.total_order_key());
    }

    #[test]
    fn a_power_is_the_transform_composed_with_itself() {
        let t = Transform::from_rotation(Vec3::new(1.0, 2.0, 2.0) * (1.0 / 3.0), 0.7)
            .then(&Transform::from_translation(Vec3::new(0.5, -1.0, 2.0)));
        let p = Vec3::new(0.3, -0.2, 1.1);
        // The special cases 0, 1 and −1 against the general rule.
        assert_eq!(t.power(0), Transform::IDENTITY);
        assert!(t.power(1).apply_point(p).dist(t.apply_point(p)) < 1e-14);
        assert!(t.power(-1).apply_point(t.apply_point(p)).dist(p) < 1e-14);
        let mut by_steps = p;
        for k in 1..=5 {
            by_steps = t.apply_point(by_steps);
            assert!(t.power(k).apply_point(p).dist(by_steps) < 1e-13, "{k}");
            assert!(t.power(-k).apply_point(by_steps).dist(p) < 1e-13, "{k}");
        }
    }

    #[test]
    fn a_turn_between_two_directions_is_the_smallest_rotation() {
        let (from, to) = (Vec3::X, Vec3::new(1.0, 1.0, 1.0).normalized().expect("a direction"));
        let centre = Vec3::new(0.5, -2.0, 1.0);
        let turn = Transform::from_turn_between(centre, from, to, None);
        assert!(turn.apply_vector(from).dist(to) < 1e-12);
        assert!(turn.apply_point(centre).dist(centre) < 1e-15, "the centre stays");
        // The axis is across both directions: a vector along it stays.
        let axis = from.cross(to).normalized().expect("an axis");
        assert!(turn.apply_vector(axis).dist(axis) < 1e-12);
        assert!(turn.is_rigid());
    }

    #[test]
    fn a_turn_about_an_axis_is_the_smallest_rotation_and_passes_the_half_turn() {
        let axis = Vec3::new(1.0, 2.0, 2.0).normalized().expect("an axis");
        let centre = Vec3::new(0.5, -2.0, 1.0);
        let u = axis
            .any_perpendicular()
            .cross(axis)
            .normalized()
            .expect("across the axis");
        let v = axis.cross(u);
        // Directions across the axis, by angles from the first: the turn about the axis is the smallest rotation.
        let across = |angle: f64| u * crate::cos(angle) + v * crate::sin(angle);
        for (from, to) in [(0.3, 1.9), (1.9, 0.3), (0.0, 3.0), (3.0, 0.0), (-1.0, 1.0)] {
            let (from, to) = (across(from), across(to));
            let about = Transform::from_turn_between(centre, from, to, Some(axis));
            let space = Transform::from_turn_between(centre, from, to, None);
            assert!(about.apply_vector(from).dist(to) < 1e-12);
            for probe in [Vec3::X, Vec3::Y, Vec3::Z] {
                assert!(about.apply_vector(probe).dist(space.apply_vector(probe)) < 1e-12);
            }
        }
        // Against each other: the half turn about the axis, the limit of the turns to directions on either side of the
        // opposite, where the turn in space has the axis of an arbitrary perpendicular.
        let (from, opposite) = (across(0.7), across(0.7 + PI));
        let half = Transform::from_turn_between(centre, from, opposite, Some(axis));
        assert!(half.apply_vector(from).dist(opposite) < 1e-12);
        assert!(half.apply_vector(axis).dist(axis) < 1e-12, "the axis stays");
        for side in [-1e-6, 1e-6] {
            let near = Transform::from_turn_between(centre, from, across(0.7 + PI + side), Some(axis));
            assert!(near.apply_vector(across(2.0)).dist(half.apply_vector(across(2.0))) < 1e-5);
        }
    }

    #[test]
    fn a_turn_between_parallel_directions_is_the_identity_and_between_opposite_ones_a_half_turn() {
        let centre = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!(
            Transform::from_turn_between(centre, Vec3::Y, Vec3::Y, None),
            Transform::IDENTITY
        );
        let half = Transform::from_turn_between(centre, Vec3::Y, -Vec3::Y, None);
        assert!(half.apply_vector(Vec3::Y).dist(-Vec3::Y) < 1e-12);
        assert!(half.apply_point(centre).dist(centre) < 1e-12);
        assert!(half.is_rigid() && !half.is_mirror());
    }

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
    fn a_reflection_mirrors_across_its_plane_and_undoes_itself() {
        let point = Vec3::new(1.0, -2.0, 0.5);
        let normal = Vec3::new(1.0, 2.0, -2.0);
        let m = Transform::from_reflection(point, normal);
        assert!(m.is_mirror());
        assert!(m.is_rigid());
        let n = normal.normalized().expect("not zero");
        // A point of the plane stays, a point off it lands as far behind the plane as it lay in front of it.
        let in_plane = point + n.cross(Vec3::X) * 3.0;
        assert!(close(m.apply_point(in_plane), in_plane));
        let p = Vec3::new(4.0, 0.3, -7.0);
        let image = m.apply_point(p);
        assert!(((image - point).dot(n) + (p - point).dot(n)).abs() <= 1e-12);
        assert!(close(image - n * (image - point).dot(n), p - n * (p - point).dot(n)));
        assert!(close(m.apply_point(image), p));
        assert!(close(m.then(&m).apply_point(p), p));
        // The sense and the length of the normal do not count.
        assert!(close(
            Transform::from_reflection(point, normal * -3.0).apply_point(p),
            image
        ));
    }

    #[test]
    fn a_reflection_in_a_plane_of_the_axes_is_exact() {
        let m = Transform::from_reflection(Vec3::ZERO, Vec3::Y);
        assert_eq!(m.linear(), Mat3::from_rows(Vec3::X, -Vec3::Y, Vec3::Z));
        assert_eq!(m.translation(), Vec3::ZERO);
        // The general form against the special one: the matrix of the test of `new` with its translation.
        let general = Transform::from_reflection(Vec3::new(1.0, 5.0, -3.0), Vec3::X);
        let by_hand = Transform::new(
            Mat3::from_rows(Vec3::new(-1.0, 0.0, 0.0), Vec3::Y, Vec3::Z),
            Vec3::new(2.0, 0.0, 0.0),
        );
        assert_eq!(general, by_hand);
    }

    #[test]
    #[should_panic(expected = "normal of a mirror plane")]
    fn a_reflection_without_a_normal_is_a_bug() {
        Transform::from_reflection(Vec3::ZERO, Vec3::ZERO);
    }

    #[test]
    fn a_scaling_about_a_centre_keeps_it_and_scales_from_it() {
        let centre = Vec3::new(3.0, -1.0, 2.0);
        let t = Transform::from_scale_about(centre, 0.5);
        assert!(close(t.apply_point(centre), centre));
        assert!(close(t.apply_point(centre + Vec3::Y * 4.0), centre + Vec3::Y * 2.0));
        assert_eq!(t.length_factor(), 0.5);
        assert!(close(t.apply_direction(Vec3::Z), Vec3::Z));
        let motion = Transform::from_rotation(Vec3::new(1.0, 2.0, 3.0), 0.4);
        assert_eq!(
            motion.length_factor(),
            1.0,
            "a rigid motion is the special case of the factor 1"
        );
        assert_eq!(motion.apply_direction(Vec3::X), motion.apply_vector(Vec3::X));
        let scaled = motion.then(&Transform::from_scale(3.0));
        assert!(close(scaled.apply_direction(Vec3::X), motion.apply_vector(Vec3::X)));
    }

    #[test]
    fn a_segment_goes_onto_another_one_turned_and_scaled() {
        let from = [Vec3::new(1.0, 2.0, 0.0), Vec3::new(4.0, 6.0, 0.0)];
        let beside = from[0] + Vec3::Z.cross(from[1] - from[0]);
        for (to, factor) in [
            ([Vec3::new(-7.0, 0.5, 0.0), Vec3::new(-7.0, 10.5, 0.0)], 2.0),
            // The other way round, a half turn, and where it is.
            ([from[1], from[0]], 1.0),
            (from, 1.0),
        ] {
            let t = Transform::from_segment_onto(from, to, Some(Vec3::Z)).expect("both have a length");
            assert!(close(t.apply_point(from[0]), to[0]) && close(t.apply_point(from[1]), to[1]));
            assert!((t.scale() - factor).abs() < 1e-12);
            // The left side stays the left side, at a right angle and as far away as the segment is long.
            assert!(close(t.apply_point(beside), to[0] + Vec3::Z.cross(to[1] - to[0])));
        }
        let short = [from[0], from[0] + Vec3::X * (LINEAR_RESOLUTION / 2.0)];
        assert!(Transform::from_segment_onto(from, short, None).is_none());
        assert!(Transform::from_segment_onto(short, from, None).is_none());
    }

    #[test]
    fn only_a_motion_without_scale_is_rigid() {
        let motion = Transform::from_rotation(Vec3::new(1.0, 2.0, 3.0), 0.7)
            .then(&Transform::from_translation(Vec3::new(5.0, -1.0, 2.0)));
        assert!(motion.is_rigid());
        assert!(Transform::IDENTITY.is_rigid());
        assert!(!motion.then(&Transform::from_scale(1.0 + 1e-6)).is_rigid());
        assert!(
            Transform::from_scale(-1.0).is_rigid(),
            "a point reflection keeps lengths"
        );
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
