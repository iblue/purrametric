//! Cones of directions: mostly the normals of a surface over a region, for `tangent_cone` the tangents of a curve.
//! The start points of the intersections rest on them: two pieces whose cones are separated have no closed branch.
//!
//! Every cone a type gives is grown by [`ANGULAR_RESOLUTION`] beyond the half angle its formula yields
//! ([`NormalCone::rounded`]): the directions it must contain are evaluated with rounding, and so are its axis and
//! half angle. [`NormalCone::contains`] and [`NormalCone::is_separated`] then decide without a tolerance of their own.

use std::f64::consts::PI;

use pm_numerics::{ANGULAR_RESOLUTION, Vec3, asin, sin, sin_cos};

/// A cone of directions around a unit axis.
///
/// Invariant: `axis` is a unit vector; 0 ≤ `half_angle` ≤ π, where π means "no statement" (every direction).
/// Established by [`NormalCone::new`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NormalCone {
    axis: Vec3,
    half_angle: f64,
}

impl NormalCone {
    /// The cone around `axis` with `half_angle`; a half angle above π is cut to π.
    ///
    /// # Preconditions
    /// `axis` is a unit vector (within the angular resolution); `half_angle` ≥ 0.
    pub fn new(axis: Vec3, half_angle: f64) -> NormalCone {
        assert!(axis.is_unit(), "the axis of a cone is a unit vector, got {axis:?}");
        assert!(
            half_angle >= 0.0,
            "the half angle of a cone is not negative, got {half_angle}"
        );
        NormalCone {
            axis,
            half_angle: half_angle.min(PI),
        }
    }

    /// The cone around `axis` with `half_angle` grown by [`ANGULAR_RESOLUTION`]: the cone of a type, whose axis and
    /// half angle are computed with rounding and must contain directions evaluated with rounding (see the module).
    ///
    /// # Preconditions
    /// As for [`NormalCone::new`].
    pub fn rounded(axis: Vec3, half_angle: f64) -> NormalCone {
        NormalCone::new(axis, half_angle + ANGULAR_RESOLUTION)
    }

    /// The cone of every direction: no statement.
    pub fn all() -> NormalCone {
        NormalCone {
            axis: Vec3::Z,
            half_angle: PI,
        }
    }

    /// The axis, a unit vector.
    pub fn axis(&self) -> Vec3 {
        self.axis
    }

    /// The half opening angle, from 0 to π.
    pub fn half_angle(&self) -> f64 {
        self.half_angle
    }

    /// True if the cone makes no statement (half angle π).
    pub fn is_all(&self) -> bool {
        self.half_angle >= PI
    }

    /// True if the unit vector `direction` lies in the cone (on its boundary included).
    pub fn contains(&self, direction: Vec3) -> bool {
        self.axis.angle(direction) <= self.half_angle
    }

    /// True if neither a direction of `self` nor its opposite lies in `other`: the angle between the axes and the
    /// angle between `axis` and −`other.axis` are both larger than the sum of the half angles. For the start points of
    /// the geometric algorithms.
    pub fn is_separated(&self, other: &NormalCone) -> bool {
        let sum = self.half_angle + other.half_angle;
        let gamma = self.axis.angle(other.axis);
        gamma > sum && PI - gamma > sum
    }

    /// The smallest cone containing both. With γ the angle between the axes: if `other` lies in `self` (γ +
    /// other.half_angle ≤ half_angle), `self`; conversely `other`. Otherwise the half angle is h = (γ + half_angle +
    /// other.half_angle) / 2, and the axis is turned from `axis` by h − half_angle in the plane of both axes towards
    /// `other.axis`. If h is at least π, one of them makes no statement, or the axes are opposite (γ = π within the
    /// angular resolution), no statement. For types whose cone is assembled from pieces.
    pub fn merged(&self, other: &NormalCone) -> NormalCone {
        let gamma = self.axis.angle(other.axis);
        if gamma + other.half_angle <= self.half_angle {
            return *self;
        }
        if gamma + self.half_angle <= other.half_angle {
            return *other;
        }
        let h = (gamma + self.half_angle + other.half_angle) / 2.0;
        if h >= PI || self.is_all() || other.is_all() || PI - gamma <= ANGULAR_RESOLUTION {
            return NormalCone::all();
        }
        let towards = other.axis.perpendicular_to(self.axis);
        let Some(w) = towards.normalized() else {
            return NormalCone::all();
        };
        let (s, c) = sin_cos(h - self.half_angle);
        let axis = (self.axis * c + w * s).normalized().unwrap_or(self.axis);
        NormalCone { axis, half_angle: h }
    }

    /// The cone of the directions that the directions of `self` take when projected onto the plane perpendicular to
    /// the unit vector `d`. With γ the angle between `axis` and `d`: if `self` contains `d` or −`d`, no statement.
    /// Otherwise the axis is the projection of `axis`, normalized, and the half angle δ with sin δ = sin(half_angle) /
    /// sin γ, grown by the angular resolution: seen from `d` the cone appears under this angle (the right spherical
    /// triangle of `d`, `axis` and the point where the great circle through `d` touches the cone). For extrusion and
    /// revolution.
    ///
    /// # Preconditions
    /// `d` is a unit vector.
    pub fn projected(&self, d: Vec3) -> NormalCone {
        assert!(d.is_unit(), "a cone is projected along a unit vector, got {d:?}");
        let gamma = self.axis.angle(d);
        if self.half_angle >= gamma || self.half_angle >= PI - gamma {
            return NormalCone::all();
        }
        let Some(axis) = self.axis.perpendicular_to(d).normalized() else {
            return NormalCone::all();
        };
        let ratio = (sin(self.half_angle) / sin(gamma)).min(1.0);
        NormalCone {
            axis,
            half_angle: (asin(ratio) + ANGULAR_RESOLUTION).min(PI),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

    use pm_numerics::{cos, sqrt};

    use super::*;

    fn unit(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z).normalized().expect("not zero")
    }

    #[test]
    fn separated_needs_both_angles_large() {
        let a = NormalCone::new(Vec3::Z, 0.1);
        assert!(a.is_separated(&NormalCone::new(Vec3::X, 0.1)));
        assert!(!a.is_separated(&NormalCone::new(-Vec3::Z, 0.1)));
        assert!(!a.is_separated(&NormalCone::new(unit(1.0, 0.0, 1.0), 0.7)));
        assert!(!NormalCone::all().is_separated(&a));
    }

    #[test]
    fn merged_contains_both_cones() {
        let a = NormalCone::new(Vec3::Z, 0.2);
        let b = NormalCone::new(unit(1.0, 0.0, 1.0), 0.1);
        let m = a.merged(&b);
        for cone in [a, b] {
            for k in 0..16 {
                let phi = k as f64 * std::f64::consts::TAU / 16.0;
                let (s, c) = sin_cos(phi);
                let side = (cone.axis().cross(Vec3::Y)).normalized().expect("not parallel");
                let up = cone.axis().cross(side);
                let rim = cone.axis() * cos(cone.half_angle()) + (side * c + up * s) * sin(cone.half_angle());
                assert!(m.axis().angle(rim) <= m.half_angle() + 1e-12);
            }
        }
        assert!((m.half_angle() - (FRAC_PI_4 + 0.3) / 2.0).abs() < 1e-12);
    }

    #[test]
    fn merged_keeps_a_contained_cone_out() {
        let big = NormalCone::new(Vec3::Z, 1.0);
        let small = NormalCone::new(unit(0.1, 0.0, 1.0), 0.1);
        assert_eq!(big.merged(&small), big);
        assert_eq!(small.merged(&big), big);
        assert!(
            NormalCone::new(Vec3::Z, 0.1)
                .merged(&NormalCone::new(-Vec3::Z, 0.1))
                .is_all()
        );
    }

    #[test]
    fn projected_follows_the_spherical_triangle() {
        let cone = NormalCone::new(Vec3::X, 0.3);
        let p = cone.projected(Vec3::Z);
        assert!((p.axis() - Vec3::X).length() < 1e-15);
        assert!((p.half_angle() - 0.3).abs() < 1e-10);
        let oblique = NormalCone::new(unit(1.0, 0.0, 1.0), 0.2).projected(Vec3::Z);
        let expected = asin(sin(0.2) * sqrt(2.0));
        assert!((oblique.half_angle() - expected).abs() < 1e-10);
        assert!(NormalCone::new(Vec3::Z, 0.1).projected(Vec3::Z).is_all());
        assert!(NormalCone::new(Vec3::X, FRAC_PI_2).projected(Vec3::Z).is_all());
    }

    #[test]
    fn a_rounded_cone_is_grown_by_the_angular_resolution() {
        let exact = NormalCone::new(Vec3::Z, 0.3);
        let rounded = NormalCone::rounded(Vec3::Z, 0.3);
        assert_eq!(rounded.axis(), exact.axis());
        assert_eq!(rounded.half_angle(), 0.3 + ANGULAR_RESOLUTION);
        // A direction a few units of rounding outside the exact cone lies in the rounded one.
        let (s, c) = sin_cos(0.3 + 1e-14);
        let beyond = Vec3::new(s, 0.0, c);
        assert!(!exact.contains(beyond) && rounded.contains(beyond));
        assert_eq!(NormalCone::rounded(Vec3::Z, PI).half_angle(), PI);
    }

    #[test]
    fn contains_includes_the_rim() {
        let cone = NormalCone::new(Vec3::Z, FRAC_PI_4);
        assert!(cone.contains(unit(1.0, 0.0, 1.0 + 1e-9)));
        assert!(!cone.contains(unit(1.0, 0.0, 0.9)));
        assert!(NormalCone::all().contains(-Vec3::Z));
    }
}
