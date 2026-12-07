//! Motions: what the manipulator of the tool Transform and the tool Duplicate move points by.

use pm_geometry::Frame;
use pm_numerics::{Transform, Vec3};

use crate::error::{CageError, Parameter};

/// A motion of space: a translation, a rotation about an axis, or a scaling about a point along the axes of a frame.
///
/// A motion can be weighted ([`Motion::weighted`]): the soft selection moves the vertices around the selection by the
/// motion scaled by their weight. A weight of 1 is the motion, a weight of 0 leaves every point where it is.
///
/// Invariant: none; [`Motion::check`] says whether the numbers are usable, and the tools that take a motion call it.
///
/// # Cost
/// At most 160 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motion {
    /// Every point moves by `offset`, in millimetres.
    Translation {
        /// The shift.
        offset: Vec3,
    },
    /// Every point turns by `angle` about the axis through `pivot` along `axis`, counter-clockwise looking against the
    /// axis.
    Rotation {
        /// A point of the axis, in millimetres.
        pivot: Vec3,
        /// The direction of the axis; any length above zero.
        axis: Vec3,
        /// The angle, in radians.
        angle: f64,
    },
    /// Every point is stretched about the origin of `frame`: its coordinates along the x, y and z axes of the frame
    /// are multiplied by the three factors. The frame is the space the tool was used in (the world, the view, the
    /// selection, the normal) with the pivot as its origin.
    Scaling {
        /// The pivot and the axes of the scaling.
        frame: Frame,
        /// The factors along the axes of the frame; 1 leaves a coordinate, 0 flattens onto the plane of the other two,
        /// a negative factor mirrors.
        factors: [f64; 3],
    },
}

/// A motion with its numbers worked out, to move many points by it.
///
/// Invariant: it is the map of the motion it was made from. Established by [`Motion::map`].
///
/// # Cost
/// At most 200 bytes, `Copy`; applying it is a few multiplications and allocates nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionMap {
    kind: MapKind,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum MapKind {
    Shift(Vec3),
    Turn(Transform),
    Stretch { frame: Frame, factors: [f64; 3] },
}

impl Motion {
    /// Checks that the numbers of the motion are usable.
    ///
    /// # Errors
    /// [`CageError::ValueOutOfRange`] with [`Parameter::Motion`] if a number is not finite, or the axis of a rotation
    /// has no direction.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{CageError, Motion, Parameter};
    ///
    /// assert_eq!(Motion::Translation { offset: Vec3::X }.check(), Ok(()));
    /// let no_axis = Motion::Rotation { pivot: Vec3::ZERO, axis: Vec3::ZERO, angle: 1.0 };
    /// assert_eq!(no_axis.check(), Err(CageError::ValueOutOfRange(Parameter::Motion)));
    /// ```
    pub fn check(&self) -> Result<(), CageError> {
        let usable = match *self {
            Motion::Translation { offset } => offset.is_finite(),
            Motion::Rotation { pivot, axis, angle } => {
                pivot.is_finite() && angle.is_finite() && axis.is_finite() && axis.normalized().is_some()
            }
            Motion::Scaling { frame, factors } => frame.origin().is_finite() && factors.iter().all(|f| f.is_finite()),
        };
        if usable {
            Ok(())
        } else {
            Err(CageError::ValueOutOfRange(Parameter::Motion))
        }
    }

    /// The motion scaled by a weight: a translation by the weight, a rotation by the weighted angle, a scaling to
    /// 1 + weight · (factor − 1) along each axis.
    ///
    /// # Parameters
    /// - `weight`: the weight, 0 to 1 for a soft selection; any finite number is allowed.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::Motion;
    ///
    /// let shift = Motion::Translation { offset: Vec3::new(2.0, 0.0, 0.0) };
    /// assert_eq!(shift.weighted(0.25), Motion::Translation { offset: Vec3::new(0.5, 0.0, 0.0) });
    /// ```
    pub fn weighted(&self, weight: f64) -> Motion {
        match *self {
            Motion::Translation { offset } => Motion::Translation {
                offset: offset * weight,
            },
            Motion::Rotation { pivot, axis, angle } => Motion::Rotation {
                pivot,
                axis,
                angle: angle * weight,
            },
            Motion::Scaling { frame, factors } => Motion::Scaling {
                frame,
                factors: factors.map(|factor| 1.0 + weight * (factor - 1.0)),
            },
        }
    }

    /// The map of the motion.
    ///
    /// # Preconditions
    /// The motion passes [`Motion::check`].
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_numerics::Vec3;
    /// use pm_subd::Motion;
    ///
    /// // A quarter turn about the z axis through the point (1, 0, 0) takes the origin to (1, -1, 0).
    /// let turn = Motion::Rotation { pivot: Vec3::X, axis: Vec3::Z, angle: FRAC_PI_2 };
    /// let image = turn.map().apply(Vec3::ZERO);
    /// assert!(image.dist(Vec3::new(1.0, -1.0, 0.0)) < 1e-12);
    /// ```
    pub fn map(&self) -> MotionMap {
        let kind = match *self {
            Motion::Translation { offset } => MapKind::Shift(offset),
            Motion::Rotation { pivot, axis, angle } => {
                MapKind::Turn(Transform::from_rotation_about(pivot, axis, angle))
            }
            Motion::Scaling { frame, factors } => MapKind::Stretch { frame, factors },
        };
        MotionMap { kind }
    }
}

impl MotionMap {
    /// The image of a point.
    ///
    /// # Cost
    /// O(1), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::Motion;
    ///
    /// let map = Motion::Translation { offset: Vec3::new(0.0, 2.0, 0.0) }.map();
    /// assert_eq!(map.apply(Vec3::X), Vec3::new(1.0, 2.0, 0.0));
    /// ```
    pub fn apply(&self, point: Vec3) -> Vec3 {
        match self.kind {
            MapKind::Shift(offset) => point + offset,
            MapKind::Turn(transform) => transform.apply_point(point),
            MapKind::Stretch { frame, factors } => {
                let local = frame.local(point);
                frame.global(Vec3::new(
                    local.x * factors[0],
                    local.y * factors[1],
                    local.z * factors[2],
                ))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;

    fn turned() -> Frame {
        Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::Y).expect("a frame")
    }

    #[test]
    fn a_translation_adds_its_offset() {
        let motion = Motion::Translation {
            offset: Vec3::new(1.0, -2.0, 3.0),
        };
        assert_eq!(motion.map().apply(Vec3::new(1.0, 1.0, 1.0)), Vec3::new(2.0, -1.0, 4.0));
    }

    #[test]
    fn a_rotation_keeps_its_axis_and_turns_the_rest() {
        let motion = Motion::Rotation {
            pivot: Vec3::new(1.0, 1.0, 0.0),
            axis: Vec3::new(0.0, 0.0, 2.0),
            angle: FRAC_PI_2,
        };
        let map = motion.map();
        assert!(map.apply(Vec3::new(1.0, 1.0, 5.0)).dist(Vec3::new(1.0, 1.0, 5.0)) < 1e-12);
        assert!(map.apply(Vec3::new(2.0, 1.0, 0.0)).dist(Vec3::new(1.0, 2.0, 0.0)) < 1e-12);
    }

    #[test]
    fn a_scaling_stretches_along_the_axes_of_its_frame_about_its_origin() {
        let frame = turned();
        let motion = Motion::Scaling {
            frame,
            factors: [2.0, 1.0, 0.5],
        };
        let map = motion.map();
        assert_eq!(map.apply(frame.origin()), frame.origin());
        // The frame is the world turned: its x axis is the world y axis, its y axis the negative world x axis.
        let image = map.apply(frame.origin() + frame.x() * 3.0 + frame.y() * 1.0 + frame.z() * 4.0);
        let expected = frame.origin() + frame.x() * 6.0 + frame.y() * 1.0 + frame.z() * 2.0;
        assert!(image.dist(expected) < 1e-12, "{image:?}");
    }

    #[test]
    fn a_weight_scales_every_kind_of_motion_and_the_weight_one_is_the_motion() {
        let frame = turned();
        let motions = [
            Motion::Translation {
                offset: Vec3::new(4.0, 0.0, -2.0),
            },
            Motion::Rotation {
                pivot: Vec3::X,
                axis: Vec3::Y,
                angle: PI / 2.0,
            },
            Motion::Scaling {
                frame,
                factors: [3.0, 1.0, -1.0],
            },
        ];
        let point = Vec3::new(0.5, 2.0, -1.0);
        for motion in motions {
            assert_eq!(motion.weighted(1.0).map().apply(point), motion.map().apply(point));
            assert!(
                motion.weighted(0.0).map().apply(point).dist(point) < 1e-12,
                "{motion:?}"
            );
        }
        assert_eq!(
            motions[2].weighted(0.5),
            Motion::Scaling {
                frame,
                factors: [2.0, 1.0, 0.0]
            }
        );
        assert!(matches!(motions[1].weighted(0.5), Motion::Rotation { angle, .. } if (angle - PI / 4.0).abs() < 1e-15));
    }

    #[test]
    fn numbers_that_are_no_numbers_or_an_axis_without_direction_fail_the_check() {
        let bad = [
            Motion::Translation {
                offset: Vec3::new(f64::NAN, 0.0, 0.0),
            },
            Motion::Rotation {
                pivot: Vec3::ZERO,
                axis: Vec3::ZERO,
                angle: 0.0,
            },
            Motion::Rotation {
                pivot: Vec3::ZERO,
                axis: Vec3::Z,
                angle: f64::INFINITY,
            },
            Motion::Scaling {
                frame: Frame::WORLD,
                factors: [1.0, f64::NAN, 1.0],
            },
        ];
        for motion in bad {
            assert_eq!(
                motion.check(),
                Err(CageError::ValueOutOfRange(Parameter::Motion)),
                "{motion:?}"
            );
        }
        assert_eq!(
            Motion::Scaling {
                frame: Frame::WORLD,
                factors: [0.0, -1.0, 1.0]
            }
            .check(),
            Ok(())
        );
    }
}
