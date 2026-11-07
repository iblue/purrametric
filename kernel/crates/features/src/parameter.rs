//! Where the lengths and angles of a feature's parameters lie in space: for each of them (the length of an extrusion,
//! the angle of a revolution, the radius of a set of a fillet, the measures of a chamfer, the distance of a construction plane) the line or the
//! circle along which its value is measured, in the state before the feature. An application draws a mark there and
//! lets the user drag it to change the value. The feature decides where, because only it knows from which objects it
//! builds; the application only evaluates the line or the circle at the value it shows.
//!
//! Why the kernel: where a length or an angle lies is geometry of the model (the middle of a profile, the normal of a
//! sketch, the foot on an axis, the normals of the faces at an edge), and the application computes no geometry.
//! Rejected: the application deriving it from the meshes and sketches it shows, which would compute the same model
//! geometry a second time, approximated by the tessellation. Why a frame per line and circle: the application then
//! works in the plane of the frame, as in the plane of a sketch, and needs no vector algebra in space.

use pm_geometry::Frame;
use pm_numerics::{Vec3, cos, sin};

/// Which number of a feature's parameters a [`ParameterLocation`] is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FeatureParameter {
    /// The one number of the extent: the length of a one-sided blind extrusion or the total length of a symmetric one;
    /// the angle of a one-sided revolution or the total angle of a symmetric one.
    Extent,
    /// The number of the first of two sides: its blind length, or its angle.
    First,
    /// The number of the second of two sides.
    Second,
    /// The radius of the set of a fillet with this index.
    Radius(usize),
    /// The width or the first offset of the set of a chamfer with this index.
    ChamferFirst(usize),
    /// The second offset of the set of a chamfer with this index.
    ChamferSecond(usize),
    /// The angle of the set of a chamfer with this index.
    ChamferAngle(usize),
    /// The distance of a construction plane from the plane it is offset from.
    Distance,
    /// The angle of a construction plane about its line.
    Angle,
    /// The whole angle of the twist of a sweep.
    Twist,
    /// The diameter of the bore of a hole.
    HoleDiameter,
    /// The depth of a blind hole to its shoulder.
    HoleDepth,
    /// The diameter of the counterbore or the countersink of a hole.
    HeadDiameter,
    /// The depth of the counterbore of a hole.
    HeadDepth,
}

/// The line or the circle along which a parameter's value is measured, each in a frame of its own, so that whoever
/// draws it works in the plane of that frame (as in the plane of a sketch).
///
/// Invariants: `rate` and `radius` are above 0. Established by the features that make them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ParameterGeometry {
    /// A length along the x axis of `frame`: the value v lies at (rate · v, 0, 0) in the frame, the value 0 at its
    /// origin; the axes y and z complete it in no particular way.
    Linear {
        /// The line: the origin where the value 0 lies, x the direction in which the value grows.
        frame: Frame,
        /// How far the point moves per unit of the value: 1, or 1/2 for a total that spreads to both sides.
        rate: f64,
    },
    /// An angle about the z axis of `frame`: the value v lies at radius · (cos(rate · v), sin(rate · v), 0) in the
    /// frame, i.e. turned counterclockwise looking against z from x, where the value 0 lies.
    Angular {
        /// The circle: the origin its centre on the axis, z the axis, x towards the point at the value 0.
        frame: Frame,
        /// The radius of the circle.
        radius: f64,
        /// How far the point turns per unit of the value: 1, or 1/2 for a total that spreads to both sides.
        rate: f64,
    },
}

impl ParameterGeometry {
    /// The line along `direction` from `origin`, the value 0 there, at `rate`.
    ///
    /// # Preconditions
    /// `direction` is a unit vector; `rate` > 0.
    pub fn linear(origin: Vec3, direction: Vec3, rate: f64) -> ParameterGeometry {
        let frame = Frame::new(origin, direction.any_perpendicular(), direction)
            .expect("a perpendicular is not parallel to the direction");
        ParameterGeometry::Linear { frame, rate }
    }

    /// The circle about the axis through `center` along `axis` through `center + from`, the value 0 there, at `rate`;
    /// none if `from` is parallel to the axis (within the angular resolution), so that it gives no circle.
    ///
    /// # Preconditions
    /// `axis` is a unit vector; `rate` > 0.
    pub fn angular(center: Vec3, axis: Vec3, from: Vec3, rate: f64) -> Option<ParameterGeometry> {
        let frame = Frame::new(center, axis, from)?;
        Some(ParameterGeometry::Angular {
            frame,
            radius: from.dot(frame.x()),
            rate,
        })
    }

    /// The point at which the value `value` lies.
    ///
    /// # Cost
    /// O(1).
    pub fn point(&self, value: f64) -> Vec3 {
        match *self {
            ParameterGeometry::Linear { frame, rate } => frame.global(Vec3::new(rate * value, 0.0, 0.0)),
            ParameterGeometry::Angular { frame, radius, rate } => {
                let angle = rate * value;
                frame.global(Vec3::new(radius * cos(angle), radius * sin(angle), 0.0))
            }
        }
    }
}

/// A number of a feature's parameters with the line or the circle along which it is measured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParameterLocation {
    /// Which number.
    pub parameter: FeatureParameter,
    /// Where it lies.
    pub geometry: ParameterGeometry,
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_numerics::Transform;

    use super::*;

    const EPS: f64 = 1e-12;

    #[test]
    fn a_length_lies_along_its_line_at_its_rate() {
        let linear = ParameterGeometry::linear(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, 0.5);
        assert!((linear.point(10.0) - Vec3::new(1.0, 2.0, 8.0)).length() < EPS);
        assert!((linear.point(0.0) - Vec3::new(1.0, 2.0, 3.0)).length() < EPS);
    }

    #[test]
    fn an_angle_turns_counterclockwise_looking_against_its_axis() {
        let center = Vec3::new(0.0, 0.0, 5.0);
        let angular = ParameterGeometry::angular(center, Vec3::Z, Vec3::X * 2.0, 1.0).expect("a circle");
        assert!((angular.point(FRAC_PI_2) - Vec3::new(0.0, 2.0, 5.0)).length() < EPS);
        let half = ParameterGeometry::angular(center, -Vec3::Z, Vec3::X * 2.0, 0.5).expect("a circle");
        assert!(
            (half.point(2.0 * FRAC_PI_2) - Vec3::new(0.0, -2.0, 5.0)).length() < EPS,
            "half of the value, the other way round"
        );
    }

    #[test]
    fn an_angle_turns_as_the_rotation_about_its_axis() {
        let (center, axis, from) = (
            Vec3::new(1.0, -2.0, 0.5),
            Vec3::new(0.6, 0.0, 0.8),
            Vec3::new(0.0, 3.0, 0.0),
        );
        let angular = ParameterGeometry::angular(center, axis, from, 1.0).expect("a circle");
        for angle in [0.3, 2.0, 5.5] {
            let turned = Transform::from_rotation_about(center, axis, angle).apply_point(center + from);
            assert!((angular.point(angle) - turned).length() < EPS, "{angle}");
        }
    }

    #[test]
    fn a_point_on_the_axis_gives_no_circle() {
        assert_eq!(
            ParameterGeometry::angular(Vec3::ZERO, Vec3::Z, Vec3::Z * 3.0, 1.0),
            None
        );
    }
}
