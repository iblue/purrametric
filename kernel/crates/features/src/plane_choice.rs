//! The choice of a plane something stands on: a base plane, a planar face or a construction plane. Sketches lie on
//! one, construction planes are offset from one. Resolving the choice to a plane and the frame a sketch gets on that
//! plane happen here and nowhere else.

use pm_analysis::prelude::*;
use pm_geometry::{Frame, Surface};
use pm_naming::{EntityKind, Reference};
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec2, Vec3, equal_exact};
use pm_oriented_geometry::prelude::*;

use crate::error::{FeatureError, ParameterError};
use crate::reference::{Located, Resolution};
use crate::state::State;

/// One of the three base planes through the origin of the world.
///
/// The base planes are values, not objects: they never change and need neither a reference nor a name. Their frames
/// follow from the same rule as those of a face ([`ChosenPlane::frame`]); the axes below are its result, not a second
/// case.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BasePlane {
    /// Normal Z, x = X, y = Y.
    Top,
    /// Normal −Y, x = X, y = Z.
    Front,
    /// Normal X, x = Y, y = Z.
    Right,
}

impl BasePlane {
    /// The normal of the plane, seen from the side the sketch looks from.
    pub fn normal(self) -> Vec3 {
        match self {
            BasePlane::Top => Vec3::Z,
            BasePlane::Front => -Vec3::Y,
            BasePlane::Right => Vec3::X,
        }
    }

    /// The plane through the origin with [`BasePlane::normal`]. "Parallel to Z" is decided exactly here, because the
    /// normals of the base planes are exact.
    pub fn chosen(self) -> ChosenPlane {
        let normal = self.normal();
        ChosenPlane {
            normal,
            origin: Vec3::ZERO,
            parallel_to_z: equal_exact(
                &normal.cross(Vec3::Z),
                &Vec3::ZERO,
                "the normals of the base planes are exact, their cross product with an axis exactly 0",
            ),
        }
    }

    /// The frame of a sketch on this plane, with the normal reversed if `flip` ([`ChosenPlane::frame`]).
    pub fn frame(self, flip: bool) -> Frame {
        self.chosen().frame(flip)
    }
}

/// A plane as the rule for the frame of a sketch needs it: its unit normal as the chosen object has it, its origin
/// (the projection of the origin of the world onto it) and whether the normal counts as parallel to Z.
///
/// Why "parallel to Z" is part of the plane and not decided from the normal again: for a face it is decided over the
/// extent of the face ([`PlaneChoice::On`]), for a construction plane it was decided when the plane was made from its
/// source; the normal alone does not say it. Why the origin and not any point of the plane: the origin of a
/// construction plane is taken over as it is, so that a sketch on a plane at distance 0 gets the origin of the same
/// sketch on the source without projecting it a second time.
///
/// Invariants: `normal` has length 1; `origin` lies in the plane where the normal through the origin of the world
/// meets it, (q · n) · n for any point q of the plane, within the linear resolution. Established by
/// [`BasePlane::chosen`] and [`PlaneChoice::chosen`], kept by [`ChosenPlane::offset`].
///
/// # Cost
/// 56 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChosenPlane {
    /// The unit normal: of a base plane by its table, of a face out of the material, of a construction plane the z
    /// axis of its frame.
    pub normal: Vec3,
    /// The projection of the origin of the world onto the plane.
    pub origin: Vec3,
    /// True if the normal is parallel to Z by the rule for directions.
    pub parallel_to_z: bool,
}

impl ChosenPlane {
    /// The plane with the unit normal `normal` through the point `point`, its origin projected from it as
    /// (q · n) · n.
    ///
    /// # Preconditions
    /// `normal` has length 1.
    ///
    /// # Cost
    /// O(1).
    pub fn through(point: Vec3, normal: Vec3, parallel_to_z: bool) -> ChosenPlane {
        ChosenPlane {
            normal,
            origin: normal * point.dot(normal),
            parallel_to_z,
        }
    }

    /// The same plane moved by `distance` along its normal; the origin moves along the normal and stays the
    /// projection of the origin of the world, parallel to Z as before, because the normal stays.
    ///
    /// # Cost
    /// O(1).
    pub fn offset(&self, distance: f64) -> ChosenPlane {
        ChosenPlane {
            origin: self.origin + self.normal * distance,
            ..*self
        }
    }

    /// The frame of a sketch on the plane, the normal reversed if `flip`:
    ///
    /// 1. **Origin:** the projection of the origin of the world onto the plane ([`ChosenPlane::origin`]).
    /// 2. **x axis:** if parallel to Z, the projection of X onto the plane; otherwise Z × n, the horizontal direction
    ///    in the plane, with n the normal after `flip`.
    /// 3. **Frame:** right-handed with y = n × x.
    ///
    /// Why, as e.g. Onshape does it too: the frame depends only on the plane, not on where a face lies in it or how
    /// its surface is parametrized. If a face moves within its plane because a dimension changes, the sketch stays,
    /// and a hole dimensioned to the origin stays where it was. Rejected: the frame of the plane of the face, which
    /// depends on how the plane arose (for a side face on the start and direction of a line in the sketch below;
    /// drawn the other way round, the sketch would turn on the face).
    ///
    /// The price: the x axis switches at the threshold between parallel and tilted; only a face whose tilt crosses the
    /// threshold turns its sketch. On a tilted plane `flip` reverses the x axis with the normal (Z × (−n)), on one
    /// parallel to Z it keeps it.
    ///
    /// # Cost
    /// O(1).
    pub fn frame(&self, flip: bool) -> Frame {
        let normal = if flip { -self.normal } else { self.normal };
        let x = if self.parallel_to_z {
            Vec3::X
        } else {
            Vec3::Z.cross(normal)
        };
        Frame::new(self.origin, normal, x).expect("the x axis of a sketch is not parallel to its normal")
    }
}

/// The plane something stands on: a sketch lies on it, a construction plane is offset from it.
///
/// Deviation: the documentation names this type `SketchPlacement`, with a variant `OnFace`. One type serves the
/// sketch and the construction plane, so that the choice of a plane is resolved in one place; the variant `On` takes
/// a reference to a planar face or to a construction plane, and the reference carries which of the two it is.
/// Rejected: a second type for the source of a construction plane beside `SketchPlacement`, which would resolve the
/// same choice twice; and a variant per kind of object, which would make every holder match on them although
/// they differ only in how the plane is read from the state.
#[derive(Clone, Debug, PartialEq)]
pub enum PlaneChoice {
    /// One of the base planes through the origin of the world.
    Base(BasePlane),
    /// A planar face or a construction plane, resolved with [`crate::Need::One`]; pieces of a split face share their
    /// plane.
    On(Reference),
}

impl PlaneChoice {
    /// The kinds of objects [`PlaneChoice::On`] takes.
    pub const KINDS: [EntityKind; 2] = [EntityKind::Face, EntityKind::Plane];

    /// The reference of [`PlaneChoice::On`]; none for a base plane.
    pub fn reference(&self) -> Option<&Reference> {
        match self {
            PlaneChoice::Base(_) => None,
            PlaneChoice::On(reference) => Some(reference),
        }
    }

    /// The reference of [`PlaneChoice::On`] to write, when it is refreshed; none for a base plane.
    pub(crate) fn reference_mut(&mut self) -> Option<&mut Reference> {
        match self {
            PlaneChoice::Base(_) => None,
            PlaneChoice::On(reference) => Some(reference),
        }
    }

    /// The plane chosen in `input`:
    ///
    /// - **Base plane:** [`BasePlane::chosen`]; `resolve` is not called.
    /// - **Face:** the resolution `resolve` returns for the reference, of kind [`PlaneChoice::KINDS`] with
    ///   [`crate::Need::One`]. The normal of the face out of the material and the origin projected from a point of its
    ///   plane; a face whose surface is no plane is [`ParameterError::NotPlanarFace`]. Parallel to Z by the rule for
    ///   directions: |Z × n| times the diagonal of the box of the face at most the linear resolution.
    /// - **Construction plane:** the z axis and the origin of its frame, parallel to Z as decided when it was made.
    ///
    /// `resolve` lets the caller resolve the reference as it must: inside a regeneration through
    /// [`crate::Regeneration`], which notes the resolution for refreshing, outside with the plain resolution.
    ///
    /// # Preconditions
    /// The resolution `resolve` returns is that of this reference in `input`.
    ///
    /// # Errors
    /// Those of `resolve`; [`ParameterError::NotPlanarFace`].
    ///
    /// # Cost
    /// The resolution and, for a face, a box of it, O(lanes of the face); O(1) otherwise.
    pub(crate) fn chosen(
        &self,
        input: &State,
        resolve: impl FnOnce(&Reference) -> Result<Resolution, FeatureError>,
    ) -> Result<ChosenPlane, FeatureError> {
        let reference = match self {
            PlaneChoice::Base(plane) => return Ok(plane.chosen()),
            PlaneChoice::On(reference) => reference,
        };
        match resolve(reference)?.hits[0] {
            Located::Face(f) => {
                let face = input.world().face(f);
                let Surface::Plane(plane) = face.surface() else {
                    return Err(FeatureError::Parameter(ParameterError::NotPlanarFace {
                        face: face.name().clone(),
                    }));
                };
                let normal = face.normal(Vec2::ZERO);
                let extent = face.bounding_box(&Transform::IDENTITY).diagonal();
                let parallel_to_z = normal.is_parallel_within(Vec3::Z, extent, LINEAR_RESOLUTION);
                Ok(ChosenPlane::through(plane.frame().origin(), normal, parallel_to_z))
            }
            Located::Plane(p) => {
                let entry = input.plane_at(p);
                Ok(ChosenPlane {
                    normal: entry.frame.z(),
                    origin: entry.frame.origin(),
                    parallel_to_z: entry.parallel_to_z,
                })
            }
            other => panic!("a reference of the kinds of a plane choice resolves to them, not to {other:?}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axes(frame: &Frame) -> (Vec3, Vec3, Vec3) {
        (frame.x(), frame.y(), frame.z())
    }

    #[test]
    fn the_rule_gives_the_axes_of_the_base_planes() {
        assert_eq!(axes(&BasePlane::Top.frame(false)), (Vec3::X, Vec3::Y, Vec3::Z));
        assert_eq!(axes(&BasePlane::Front.frame(false)), (Vec3::X, Vec3::Z, -Vec3::Y));
        assert_eq!(axes(&BasePlane::Right.frame(false)), (Vec3::Y, Vec3::Z, Vec3::X));
        for plane in [BasePlane::Top, BasePlane::Front, BasePlane::Right] {
            assert_eq!(plane.frame(false).origin(), Vec3::ZERO);
            assert_eq!(plane.chosen().normal, plane.normal());
        }
        assert!(BasePlane::Top.chosen().parallel_to_z);
        assert!(!BasePlane::Front.chosen().parallel_to_z && !BasePlane::Right.chosen().parallel_to_z);
    }

    #[test]
    fn flipping_reverses_the_normal_and_keeps_the_frame_right_handed() {
        for plane in [BasePlane::Top, BasePlane::Front, BasePlane::Right] {
            let frame = plane.frame(true);
            assert_eq!(frame.z(), -plane.normal());
            assert!(!frame.is_mirrored());
        }
        assert_eq!(axes(&BasePlane::Top.frame(true)), (Vec3::X, -Vec3::Y, -Vec3::Z));
        assert_eq!(axes(&BasePlane::Front.frame(true)), (-Vec3::X, Vec3::Z, Vec3::Y));
    }

    #[test]
    fn the_origin_is_the_projection_of_the_world_origin() {
        let plane = ChosenPlane::through(Vec3::new(3.0, 4.0, 5.0), Vec3::Z, true);
        assert_eq!(plane.origin, Vec3::new(0.0, 0.0, 5.0));
        let frame = plane.frame(false);
        assert_eq!(frame.origin(), Vec3::new(0.0, 0.0, 5.0));
        assert_eq!(frame.x(), Vec3::X);
    }

    #[test]
    fn a_tilted_plane_takes_the_horizontal_direction() {
        let normal = Vec3::new(0.0, -1.0, 1.0).normalized().expect("not zero");
        let plane = ChosenPlane::through(Vec3::new(2.0, 1.0, 1.0), normal, false);
        assert!(
            plane.origin.length() <= LINEAR_RESOLUTION,
            "the plane passes through the origin"
        );
        let frame = plane.frame(false);
        assert_eq!(frame.x(), Vec3::X);
        assert!(frame.x().dot(Vec3::Z).abs() <= LINEAR_RESOLUTION);
        assert_eq!(
            plane.frame(true).x(),
            -Vec3::X,
            "flipped, the x axis turns with the normal"
        );
    }

    #[test]
    fn an_offset_moves_the_plane_along_its_normal_and_keeps_the_rest() {
        let front = BasePlane::Front.chosen();
        let moved = front.offset(7.0);
        assert_eq!(moved.origin, Vec3::new(0.0, -7.0, 0.0));
        assert_eq!((moved.normal, moved.parallel_to_z), (front.normal, front.parallel_to_z));
        assert_eq!(
            front.offset(0.0),
            front,
            "the special case of no offset is the plane itself"
        );
        let frame = moved.frame(false);
        let base = front.frame(false);
        assert_eq!(axes(&frame), axes(&base));
        assert_eq!(frame.origin(), base.origin() + front.normal * 7.0);
    }

    #[test]
    fn only_a_reference_has_one() {
        let face = Reference::restore(
            EntityKind::Face,
            pm_naming::Name::numbered(None, pm_naming::Token::Sketch, 1),
        );
        assert_eq!(PlaneChoice::Base(BasePlane::Top).reference(), None);
        assert_eq!(PlaneChoice::On(face.clone()).reference(), Some(&face));
    }
}
