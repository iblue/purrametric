//! The numbers of a feature ([`FeatureParameter`]): every number a feature takes by value, with its kind, to read,
//! to set from an expression of the variables of the part or from a pattern that varies it, and to drive. And where
//! the lengths and angles among them lie in space: for each of them (the length of an extrusion, the angle of a
//! revolution, the radius of a set of a fillet, the measures of a chamfer, the distance of a construction plane) the
//! line or the circle along which its value is measured, in the state before the feature. An application draws a mark
//! there and lets the user drag it to change the value. The feature decides where, because only it knows from which
//! objects it builds; the application only evaluates the line or the circle at the value it shows.

use std::cmp::Ordering;

use pm_expression::{Number, NumberKind};
use pm_geometry::Frame;
use pm_numerics::{Vec3, compare_exact, cos, sin};

use crate::error::{FeatureError, ParameterError};

/// Which of two: the first or the second side or end of an extrusion, direction of a linear pattern or arm of a
/// circular one. A feature of one side has only the first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum OfTwo {
    /// The first, or the only one.
    First,
    /// The second.
    Second,
}

/// A coordinate axis of the world, or of a frame (e.g. the frame of a motion).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Coordinate {
    /// x.
    X,
    /// y.
    Y,
    /// z.
    Z,
}

impl Coordinate {
    /// The axis of `frame` this coordinate names: its x, y or z, a unit vector of the world.
    ///
    /// # Examples
    /// ```
    /// use pm_features::Coordinate;
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame");
    /// assert_eq!(Coordinate::Z.axis_of(&frame), Vec3::X);
    /// assert_eq!(Coordinate::X.axis_of(&frame), Vec3::Y);
    /// ```
    pub fn axis_of(self, frame: &Frame) -> Vec3 {
        match self {
            Coordinate::X => frame.x(),
            Coordinate::Y => frame.y(),
            Coordinate::Z => frame.z(),
        }
    }
}

/// A number of a feature: one the feature takes by value, as the user types it into a field. Every number of every
/// feature is one of these; [`crate::Feature::parameters`] lists those a feature has as it is, with their kinds. A
/// number addressed by an index (a set of a fillet or a chamfer, an instance of Instances to Vary) is addressed by its
/// index in the feature, a control of a set of a fillet by the index of its set and its index in the set. The order of
/// the variants is the order of the drivers of a feature.
///
/// Not numbers of a feature are the places a user picks in the view (the connection places of a loft, the origin of a
/// Surface Sketch) and the dimensions of a sketch, which are constraints of its sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum FeatureParameter {
    /// The one number of the extent: the length of a one-sided blind extrusion or the total length of a symmetric one;
    /// the angle of a one-sided revolution or the total angle of a symmetric one.
    Extent,
    /// The number of the first of two sides: its blind length, or its angle.
    First,
    /// The number of the second of two sides.
    Second,
    /// The offset of the end of a side of an extrusion up to an object, in mm: of the one side or the first of two
    /// ([`OfTwo::First`]), or of the second.
    EndOffset(OfTwo),
    /// The distance of the start plane of an extrusion from its sketch, in mm.
    StartOffset,
    /// The angle of a draft: of the faces of a draft feature; of the one side of an extrusion, of its first, or of
    /// both halves of a symmetric one.
    Draft,
    /// The angle of the draft of the second of two sides of an extrusion.
    SecondDraft,
    /// The size of the set of a fillet with this index: its radius or its chord width, as the fillet measures it.
    Size(usize),
    /// The size of the control of a set of a fillet: the set, the control.
    ControlSize(usize, usize),
    /// The rho of the control of a set of a conic fillet: the set, the control.
    ControlRho(usize, usize),
    /// The fraction of a control place inside an edge of a set of a fillet: the set, the control.
    ControlFraction(usize, usize),
    /// The place of the shoulder of the conic cross section of a fillet, a share.
    ConicShape,
    /// The share of the turn of the curvature-continuous cross section of a fillet that its transitions take.
    CurvatureShape,
    /// The width or the first offset of the set of a chamfer with this index.
    ChamferFirst(usize),
    /// The second offset of the set of a chamfer with this index.
    ChamferSecond(usize),
    /// The angle of the set of a chamfer with this index.
    ChamferAngle(usize),
    /// A distance: of a construction plane from the plane it is offset from, of the moved boundary of an extended
    /// sheet, of an offset sheet, of the translation of a transform along a direction.
    Distance,
    /// An angle: of a construction plane about its line, of the rotation of a transform.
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
    /// The full angle of the countersink of a hole.
    HeadAngle,
    /// The full angle of the drill point of a hole.
    TipAngle,
    /// The major diameter of the thread of a hole.
    ThreadDiameter,
    /// The pitch of the thread of a hole.
    ThreadPitch,
    /// The depth of the thread of a hole that does not run its full length.
    ThreadDepth,
    /// The share of the depth of the thread of a hole a screw engages.
    Engagement,
    /// The rise of a helix per revolution.
    Pitch,
    /// The rise of a helix from its start to its end; the height of a lip or the depth of a groove.
    Height,
    /// The number of revolutions of a helix, not necessarily whole.
    Revolutions,
    /// The half angle of the cone of a helix.
    Taper,
    /// The angle a helix starts at.
    StartAngle,
    /// The spacing of a direction of a linear pattern (a length) or of an arm of a circular one (an angle: between
    /// neighbours, or the total angle of equal spacing).
    Spacing(OfTwo),
    /// The number of instances of a direction or an arm of a pattern, the seed included.
    Count(OfTwo),
    /// The increment of the spacing of a direction or an arm of a pattern from one pair of neighbours to the next.
    Increment(OfTwo),
    /// The offset of the last instance of a direction of a linear pattern from the reference it reaches up to.
    UpToOffset(OfTwo),
    /// The own place of the modified instance of Instances to Vary with this index along a direction or an arm.
    ModifiedPlace(usize, OfTwo),
    /// The thickness of a thickened sheet or the walls of a hollowed solid; of the wall of a thin Extrude, Revolve or
    /// Sweep its one thickness, or the thickness in front of two sides.
    Thickness,
    /// The thickness behind the contours of the wall of two sides of a thin Extrude, Revolve or Sweep.
    SecondThickness,
    /// The strength of the fairing of a meowNURBS sheet, a share.
    Strength,
    /// A coordinate of the vector of the translation of a transform.
    Vector(Coordinate),
    /// The factor of the scaling of a transform.
    Factor,
    /// The share of the length of a curve at which a construction point lies, or of the range of a Face at which a line
    /// of its Surface splits it.
    Share,
    /// The degree of a rebuilt curve: of an Edit Curve, of the rebuild of a Project Curve.
    Degree,
    /// The number of control points of an Edit Curve rebuilt by a count.
    ControlPoints,
    /// The tolerance of a rebuilt curve: of an Edit Curve rebuilt within one, of the rebuild of a Project Curve.
    Tolerance,
    /// A coordinate of the offset of the move of a control point of an Edit Curve with this index: x, y and z in the
    /// frame of the world; along the tangent, the normal and the binormal in the frame of the curve. Of the offset of
    /// the entry of a Freeform with this index: along the axes of its frame.
    MoveOffset(usize, Coordinate),
    /// The weight of the move of a control point of an Edit Curve with this index, where it sets one.
    MoveWeight(usize),
    /// The width of the band of a lip or a groove, across its rim from the chain.
    Width,
    /// The falloff of the entry of a Freeform with this index, in control points.
    MoveRadius(usize),
    /// How far the nets of a Freeform may leave the Faces to run more evenly, in mm.
    Softness,
    /// The length of the derivative across the Edges of the condition of a Freeform with this index, against that of the
    /// Face.
    Tension(usize),
    /// How far the third row at the Edges of the condition of a Freeform with this index slides, in distances of the first
    /// two rows.
    Fullness(usize),
}

/// A number of a feature to read or to write, with its kind: where a feature keeps it.
pub(crate) enum NumberSlot<'f> {
    /// A real number of the kind (not [`NumberKind::Count`]).
    Real(NumberKind, &'f mut f64),
    /// A count.
    Count(&'f mut u32),
}

impl NumberSlot<'_> {
    /// A length.
    pub(crate) fn length(value: &mut f64) -> NumberSlot<'_> {
        NumberSlot::Real(NumberKind::Length, value)
    }

    /// An angle.
    pub(crate) fn angle(value: &mut f64) -> NumberSlot<'_> {
        NumberSlot::Real(NumberKind::Angle, value)
    }

    /// The kind of the number.
    pub(crate) fn kind(&self) -> NumberKind {
        match self {
            NumberSlot::Real(kind, _) => *kind,
            NumberSlot::Count(_) => NumberKind::Count,
        }
    }

    /// The number.
    pub(crate) fn get(&self) -> Number {
        match self {
            NumberSlot::Real(_, value) => Number::Real(**value),
            NumberSlot::Count(count) => Number::Count(**count),
        }
    }

    /// Writes `number`.
    ///
    /// # Preconditions
    /// A real number for a real slot, a count for a count.
    pub(crate) fn set(self, number: Number) {
        match (self, number) {
            (NumberSlot::Real(_, slot), Number::Real(value)) => *slot = value,
            (NumberSlot::Count(slot), Number::Count(count)) => *slot = count,
            (NumberSlot::Real(kind, _), Number::Count(count)) => {
                panic!("a number of the kind {kind:?} is real, not the count {count}")
            }
            (NumberSlot::Count(_), Number::Real(value)) => panic!("a count is whole, not {value}"),
        }
    }
}

/// The frame of a length, angle or direction shown while editing a feature. A direction has no value to drag.
///
/// Invariants: `rate` and `radius` are above 0. Established by the features that make them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ParameterGeometry {
    /// A direction from the origin of the frame along x, with no associated length.
    Direction {
        /// The axis of the arrow.
        frame: Frame,
    },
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
        Self::along(origin, direction, Some(rate))
    }

    /// The line along a unit direction, with its rate for a length or without one for a direction alone.
    pub(crate) fn along(origin: Vec3, direction: Vec3, rate: Option<f64>) -> ParameterGeometry {
        let frame = Frame::new(origin, direction.any_perpendicular(), direction)
            .expect("a perpendicular is not parallel to the direction");
        match rate {
            Some(rate) => ParameterGeometry::Linear { frame, rate },
            None => ParameterGeometry::Direction { frame },
        }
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

    /// The point at which `value` lies, or the origin of a direction for any value.
    ///
    /// # Cost
    /// O(1).
    pub fn point(&self, value: f64) -> Vec3 {
        match *self {
            ParameterGeometry::Direction { frame } => frame.origin(),
            ParameterGeometry::Linear { frame, rate } => frame.global(Vec3::new(rate * value, 0.0, 0.0)),
            ParameterGeometry::Angular { frame, radius, rate } => {
                let angle = rate * value;
                frame.global(Vec3::new(radius * cos(angle), radius * sin(angle), 0.0))
            }
        }
    }
}

/// A feature parameter with its measurement geometry or its direction alone.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParameterLocation {
    /// Which parameter.
    pub parameter: FeatureParameter,
    /// Where it lies.
    pub geometry: ParameterGeometry,
}

/// Checks a share as the user gave it ([`FeatureParameter::Share`]): from 0, the start, to 1, the end, both included.
///
/// # Errors
/// [`ParameterError::ShareOutOfRange`] for a share below 0, above 1 or not a number.
pub(crate) fn check_share(share: f64) -> Result<(), FeatureError> {
    let outside = share.is_nan()
        || compare_exact(share, 0.0, "a share as the user gave it, against the start") == Ordering::Less
        || compare_exact(share, 1.0, "a share as the user gave it, against the end") == Ordering::Greater;
    if outside {
        return Err(FeatureError::Parameter(ParameterError::ShareOutOfRange { share }));
    }
    Ok(())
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
    fn a_direction_alone_keeps_its_origin_and_sense() {
        let start = Vec3::new(1.0, 2.0, 3.0);
        let direction = ParameterGeometry::along(start, -Vec3::Z, None);
        let ParameterGeometry::Direction { frame } = direction else {
            panic!("no draggable length")
        };
        assert_eq!(frame.x(), -Vec3::Z);
        assert_eq!(direction.point(0.0), start);
        assert_eq!(direction.point(1.0), start);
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

    #[test]
    fn a_share_lies_between_both_ends_included() {
        for share in [0.0, 0.5, 1.0] {
            assert!(check_share(share).is_ok(), "{share}");
        }
        for share in [-0.1, 1.1, f64::INFINITY] {
            let refused = check_share(share).expect_err("outside");
            assert!(
                matches!(&refused, FeatureError::Parameter(ParameterError::ShareOutOfRange { share: named }) if *named == share),
                "{refused:?}"
            );
        }
        assert!(check_share(f64::NAN).is_err());
    }
}
