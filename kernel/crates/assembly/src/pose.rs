//! The pose of a component: the rigid motion, proper (a rotation and a translation, never a reflection or a scale),
//! from the coordinates of its definition into those of its assembly.

use std::cmp::Ordering;

use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, MODEL_EXTENT, Mat3, Transform, Vec3, classify, compare_exact,
    compare_with_tolerance,
};

/// A rigid motion without a reflection: where a component lies in its assembly.
///
/// Invariant: the motion is rigid ([`Transform::is_rigid`]) and not a mirror ([`Transform::is_mirror`]). Established
/// by [`Pose::new`] and [`Pose::from_axes`], kept by [`Pose::then`] and [`Pose::inverse`]: a composition and an
/// inverse of proper rigid motions are proper rigid motions.
///
/// # Cost
/// 96 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    motion: Transform,
}

impl Pose {
    /// The pose of a component that lies as its definition: no motion.
    pub const IDENTITY: Pose = Pose {
        motion: Transform::IDENTITY,
    };

    /// The pose of the motion `motion`.
    ///
    /// # Preconditions
    /// `motion` is rigid and not a mirror.
    ///
    /// # Examples
    /// ```
    /// use pm_assembly::Pose;
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// let pose = Pose::new(Transform::from_rotation(Vec3::Z, 0.5));
    /// assert_eq!(pose.motion(), &Transform::from_rotation(Vec3::Z, 0.5));
    /// ```
    pub fn new(motion: Transform) -> Pose {
        assert!(
            motion.is_rigid() && !motion.is_mirror(),
            "a pose is a rigid motion without a reflection, got {motion:?}"
        );
        Pose { motion }
    }

    /// The pose whose origin is `origin` and whose x and y axes are `x` and `y` (the z axis x × y), as a file stores
    /// it: none if the axes are not unit vectors perpendicular to each other within [`ANGULAR_RESOLUTION`], or the
    /// origin lies outside the model space ([`MODEL_EXTENT`]) or any number is not finite. The axes are taken as
    /// they are, not made orthonormal: a pose is read as it was written.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_assembly::Pose;
    /// use pm_numerics::Vec3;
    ///
    /// let pose = Pose::from_axes(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, -Vec3::X).expect("orthonormal");
    /// assert_eq!(pose.apply_point(Vec3::X), Vec3::new(1.0, 3.0, 3.0));
    /// assert_eq!(Pose::from_axes(Vec3::ZERO, Vec3::X, Vec3::X), None);
    /// assert_eq!(Pose::from_axes(Vec3::ZERO, Vec3::X * 2.0, Vec3::Y), None);
    /// ```
    pub fn from_axes(origin: Vec3, x: Vec3, y: Vec3) -> Option<Pose> {
        if !(origin.is_finite() && x.is_finite() && y.is_finite()) || !within_extent(origin) {
            return None;
        }
        let unit = |v: Vec3| compare_with_tolerance(v.length(), 1.0, ANGULAR_RESOLUTION) == Comparison::Within;
        let perpendicular = classify(x.dot(y), ANGULAR_RESOLUTION) == Comparison::Within;
        if !(unit(x) && unit(y) && perpendicular) {
            return None;
        }
        let z = x.cross(y);
        Some(Pose::new(Transform::new(Mat3::from_columns(x, y, z), origin)))
    }

    /// The pose of a translation by `shift`.
    ///
    /// # Examples
    /// ```
    /// use pm_assembly::Pose;
    /// use pm_numerics::Vec3;
    ///
    /// assert_eq!(Pose::translation(Vec3::X).apply_point(Vec3::Y), Vec3::new(1.0, 1.0, 0.0));
    /// ```
    pub fn translation(shift: Vec3) -> Pose {
        Pose {
            motion: Transform::from_translation(shift),
        }
    }

    /// The motion.
    pub fn motion(&self) -> &Transform {
        &self.motion
    }

    /// Where the origin of the definition lies: the translation of the motion.
    pub fn origin(&self) -> Vec3 {
        self.motion.translation()
    }

    /// The x axis of the definition in the assembly, a unit vector.
    pub fn x_axis(&self) -> Vec3 {
        self.motion.linear().column(0)
    }

    /// The y axis of the definition in the assembly, a unit vector.
    pub fn y_axis(&self) -> Vec3 {
        self.motion.linear().column(1)
    }

    /// True if the origin lies within the model space ([`MODEL_EXTENT`]): what a pose a user or a file gives must
    /// satisfy. A composition of such poses may lie beyond it.
    pub fn is_within_extent(&self) -> bool {
        within_extent(self.origin())
    }

    /// First this pose, then `next`: the pose of a component of a sub-assembly (this) in the assembly the
    /// sub-assembly lies in by `next`.
    ///
    /// # Examples
    /// ```
    /// use pm_assembly::Pose;
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// let inner = Pose::translation(Vec3::X);
    /// let outer = Pose::new(Transform::from_rotation(Vec3::Z, std::f64::consts::FRAC_PI_2));
    /// let p = inner.then(&outer).apply_point(Vec3::ZERO);
    /// assert!(p.dist(Vec3::Y) < 1e-15);
    /// ```
    pub fn then(&self, next: &Pose) -> Pose {
        Pose {
            motion: self.motion.then(&next.motion),
        }
    }

    /// The inverse motion: from the assembly into the definition.
    pub fn inverse(&self) -> Pose {
        Pose {
            motion: self.motion.inverse(),
        }
    }

    /// The point `p` of the definition in the assembly.
    pub fn apply_point(&self, p: Vec3) -> Vec3 {
        self.motion.apply_point(p)
    }

    /// The direction `d` of the definition in the assembly; a unit vector stays one.
    pub fn apply_direction(&self, d: Vec3) -> Vec3 {
        self.motion.apply_direction(d)
    }
}

/// True if every coordinate of `p` lies within ±[`MODEL_EXTENT`].
fn within_extent(p: Vec3) -> bool {
    [p.x, p.y, p.z].into_iter().all(|c| {
        compare_exact(
            c.abs(),
            MODEL_EXTENT,
            "a coordinate against the bound of the model space",
        ) != Ordering::Greater
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_3;

    use super::*;

    fn turned() -> Transform {
        Transform::from_rotation_about(Vec3::new(1.0, 2.0, 0.0), Vec3::new(0.0, 0.6, 0.8), FRAC_PI_3)
    }

    #[test]
    fn a_rigid_proper_motion_is_a_pose() {
        let pose = Pose::new(turned());
        assert_eq!(pose.motion(), &turned());
        assert_eq!(Pose::new(Transform::IDENTITY), Pose::IDENTITY);
    }

    #[test]
    #[should_panic(expected = "without a reflection")]
    fn a_reflection_is_no_pose() {
        let _ = Pose::new(Transform::from_reflection(Vec3::ZERO, Vec3::X));
    }

    #[test]
    #[should_panic(expected = "without a reflection")]
    fn a_scale_is_no_pose() {
        let _ = Pose::new(Transform::from_scale(2.0));
    }

    #[test]
    fn composition_and_inverse_are_those_of_the_motions() {
        let (a, b) = (Pose::new(turned()), Pose::translation(Vec3::new(3.0, -1.0, 2.0)));
        let p = Vec3::new(0.5, 7.0, -2.0);
        assert_eq!(a.then(&b).apply_point(p), turned().then(b.motion()).apply_point(p));
        assert!(a.inverse().apply_point(a.apply_point(p)).dist(p) < 1e-14);
        assert!(a.then(&a.inverse()).apply_point(p).dist(p) < 1e-14);
    }

    #[test]
    fn the_axes_of_a_pose_give_it_back() {
        let pose = Pose::new(turned());
        let again = Pose::from_axes(pose.origin(), pose.x_axis(), pose.y_axis()).expect("orthonormal");
        let p = Vec3::new(2.0, -3.0, 4.0);
        assert!(again.apply_point(p).dist(pose.apply_point(p)) < 1e-14);
    }

    #[test]
    fn axes_that_are_not_orthonormal_or_an_origin_outside_the_model_give_no_pose() {
        let tilt = Vec3::new(1.0, 1e-3, 0.0).normalized().expect("not zero");
        assert_eq!(Pose::from_axes(Vec3::ZERO, tilt, Vec3::Y), None, "not perpendicular");
        assert_eq!(
            Pose::from_axes(Vec3::ZERO, Vec3::X, Vec3::Y * 1.001),
            None,
            "not a unit vector"
        );
        assert_eq!(Pose::from_axes(Vec3::X * (2.0 * MODEL_EXTENT), Vec3::X, Vec3::Y), None);
        assert_eq!(Pose::from_axes(Vec3::new(f64::NAN, 0.0, 0.0), Vec3::X, Vec3::Y), None);
        assert!(
            Pose::from_axes(Vec3::X * MODEL_EXTENT, Vec3::X, Vec3::Y).is_some(),
            "at the edge"
        );
    }
}
