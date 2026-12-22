//! The choice of a plane something stands on: a base plane, a planar face or a construction plane. Sketches lie on
//! one, construction planes are offset from one. Resolving the choice to a plane and the frame a sketch gets on that
//! plane happen here and nowhere else.

use pm_analysis::prelude::*;
use pm_geometry::{Frame, Surface};
use pm_naming::{EntityKind, Reference};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, Comparison, LINEAR_RESOLUTION, Transform, Vec2, Vec3, classify, compare_with_tolerance,
    equal_exact, larger_exact, largest_exact,
};
use pm_oriented_geometry::prelude::*;

use crate::axis_choice::{AxisChoice, BaseAxis};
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

    /// The normal of the plane ([`BasePlane::normal`]) as a base axis and whether it runs against it: Top Z, Front −Y,
    /// Right X. A base plane chosen as a direction gives its normal so ([`crate::AxisChoice`] takes no base plane).
    ///
    /// # Examples
    /// ```
    /// use pm_features::{BaseAxis, BasePlane};
    ///
    /// assert_eq!(BasePlane::Front.normal_axis(), (BaseAxis::Y, true));
    /// let (axis, against) = BasePlane::Right.normal_axis();
    /// assert_eq!(axis.line().direction(), BasePlane::Right.normal());
    /// assert!(!against);
    /// ```
    pub fn normal_axis(self) -> (BaseAxis, bool) {
        match self {
            BasePlane::Top => (BaseAxis::Z, false),
            BasePlane::Front => (BaseAxis::Y, true),
            BasePlane::Right => (BaseAxis::X, false),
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

    /// The base plane whose normal lies nearest to `direction`, either way. Where several lie equally near, within the
    /// angular resolution, Front goes before Right and Right before Top: a fixed order, so that the choice does not
    /// follow the rounding of the direction.
    ///
    /// # Preconditions
    /// `direction` has length 1.
    ///
    /// # Cost
    /// O(1).
    pub fn nearest(direction: Vec3) -> BasePlane {
        let planes: [(f64, BasePlane); 3] = [BasePlane::Front, BasePlane::Right, BasePlane::Top]
            .map(|plane| (direction.dot(plane.normal()).abs(), plane));
        let nearest = largest_exact(
            planes.iter().map(|p| p.0),
            0.0,
            "the cosines to the base planes, of which the largest is the nearest; a tie changes nothing",
        );
        // No cosine lies above the largest: Greater does not occur, and those within the angular resolution of it are
        // equally near, of which the fixed order takes the first.
        planes
            .iter()
            .find(|p| match compare_with_tolerance(p.0, nearest, ANGULAR_RESOLUTION) {
                Comparison::Less => false,
                Comparison::Within | Comparison::Greater => true,
            })
            .expect("one is nearest")
            .1
    }
}

/// The extent over which a construction plane decides whether its normal is parallel to Z, in mm: the extent at which
/// the linear resolution is the angular resolution, so that the decision comes down to an angle. A plane without a face
/// has no extent of its own, and one taken from the objects that define it would make the same plane decide differently
/// by how it was made. Depends on the linear and the angular resolution.
pub(crate) const PLANE_EXTENT: f64 = LINEAR_RESOLUTION / ANGULAR_RESOLUTION;

/// A plane as the rule for the frame of a sketch needs it: its unit normal as the chosen object has it, its origin
/// (the projection of the origin of the world onto it) and whether the normal counts as parallel to Z.
///
/// Whether the normal counts as parallel to Z is part of the plane, not decided from the normal again: for a face it
/// is decided over the extent of the face ([`PlaneChoice::On`]), for a construction plane when the plane was made from
/// its source. The origin of a construction plane is taken over as it is, so that a sketch on a plane at distance 0
/// gets the origin of the same sketch on the source without projecting it a second time.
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

/// Where a construction plane is drawn: about the objects it is made of, not about the origin of its frame, which lies
/// where the origin of the world falls on it and may be far off the part. For display alone: no sketch and no feature
/// depends on it.
///
/// Invariants: `centre` lies in the plane within the linear resolution; `reach` is at least 0. Established by
/// [`ChosenPlane::place_about`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanePlace {
    /// The middle of the objects, as they lie on the plane.
    pub centre: Vec3,
    /// How far the objects reach from the centre along the plane, in mm; 0 for a single point.
    pub reach: f64,
}

impl ChosenPlane {
    /// The plane of a face or a construction plane of `input`: of a face the normal out of the material and the origin
    /// projected from a point of its plane, parallel to Z by the rule for directions (|Z × n| times the diagonal of the
    /// box of the face at most the linear resolution); of a construction plane the z axis and the origin of its frame,
    /// parallel to Z as decided when it was made.
    ///
    /// # Preconditions
    /// `located` is a face or a construction plane of `input`, as a reference of [`PlaneChoice::KINDS`] resolves.
    ///
    /// # Errors
    /// [`ParameterError::NotPlanarFace`] for a face whose surface is no plane.
    ///
    /// # Cost
    /// For a face a box of it, O(lanes of the face); O(1) otherwise.
    pub(crate) fn of_located(input: &State, located: Located) -> Result<ChosenPlane, FeatureError> {
        match located {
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

    /// The plane with the unit normal `normal` through the point `point`, made from no face: "parallel to Z" is decided
    /// over [`PLANE_EXTENT`].
    ///
    /// # Preconditions
    /// `normal` has length 1.
    ///
    /// # Cost
    /// O(1).
    pub fn free(point: Vec3, normal: Vec3) -> ChosenPlane {
        let parallel_to_z = normal.is_parallel_within(Vec3::Z, PLANE_EXTENT, LINEAR_RESOLUTION);
        ChosenPlane::through(point, normal, parallel_to_z)
    }

    /// The plane through the points `a`, `b`, `c`, its normal (c − a) × (b − a); none if they lie on one line within
    /// the linear resolution.
    ///
    /// # Cost
    /// O(1).
    pub fn through_points(a: Vec3, b: Vec3, c: Vec3) -> Option<ChosenPlane> {
        let (ab, ac) = (b - a, c - a);
        let longest = larger_exact(
            ab.length(),
            ac.length(),
            "the longer of two sides, the lever of the test below; a tie changes nothing",
        );
        let normal = ac.cross(ab);
        // The area of the parallelogram over the longer side is the distance of the other point from its line.
        let on_one_line = match classify(normal.length(), LINEAR_RESOLUTION * longest) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        if on_one_line {
            return None;
        }
        Some(ChosenPlane::free(a, normal.normalized()?))
    }

    /// The plane between this plane and `other`:
    ///
    /// - **Parallel**, within the angular resolution, either way: halfway between them, with the normal of this plane.
    /// - **Crossing:** through their line of intersection, bisecting them: the normal is that of this plane less that
    ///   of `other`, with `other_bisector` their sum, the two planes that do so.
    ///
    /// # Cost
    /// O(1).
    pub fn between(&self, other: &ChosenPlane, other_bisector: bool) -> ChosenPlane {
        let (n, m) = (self.normal, other.normal);
        if n.is_parallel_within(m, PLANE_EXTENT, LINEAR_RESOLUTION) {
            let gap = (other.origin - self.origin).dot(n);
            return ChosenPlane {
                origin: self.origin + n * (gap / 2.0),
                ..*self
            };
        }
        let across = n.cross(m);
        let (d, e) = (self.origin.dot(n), other.origin.dot(m));
        let point = (m.cross(across) * d + across.cross(n) * e) * (1.0 / across.dot(across));
        let normal = (if other_bisector { n + m } else { n - m })
            .normalized()
            .expect("the normals of crossing planes are neither equal nor opposite");
        ChosenPlane::free(point, normal)
    }

    /// The same plane moved by `distance` along its normal; the origin moves along the normal and stays the
    /// projection of the origin of the world, and whether it is parallel to Z stays, because the normal stays.
    ///
    /// # Cost
    /// O(1).
    pub fn offset(&self, distance: f64) -> ChosenPlane {
        ChosenPlane {
            origin: self.origin + self.normal * distance,
            ..*self
        }
    }

    /// The foot of `point` on the plane.
    ///
    /// # Cost
    /// O(1).
    pub fn foot(&self, point: Vec3) -> Vec3 {
        point - self.normal * (point - self.origin).dot(self.normal)
    }

    /// The place of the plane about `points`, points of the objects it is made of: the middle of the box about their
    /// feet on the plane, and the distance of the farthest foot from it; none without points.
    ///
    /// # Cost
    /// O(points).
    pub fn place_about(&self, points: &[Vec3]) -> Option<PlanePlace> {
        if points.is_empty() {
            return None;
        }
        let feet = || points.iter().map(|&point| self.foot(point));
        // The box lies along the axes of the world, so its middle may lie off a tilted plane.
        let centre = self.foot(Box3::from_points(feet()).center());
        let reach = largest_exact(
            feet().map(|foot| foot.dist(centre)),
            0.0,
            "the distances from the centre, of which the largest is the reach; a tie changes nothing",
        );
        Some(PlanePlace { centre, reach })
    }

    /// The frame of a sketch on the plane, the normal reversed if `flip`:
    ///
    /// 1. **Origin:** the projection of the origin of the world onto the plane ([`ChosenPlane::origin`]).
    /// 2. **x axis:** if parallel to Z, the projection of X onto the plane; otherwise Z × n, the horizontal direction
    ///    in the plane, with n the normal after `flip`.
    /// 3. **Frame:** right-handed with y = n × x.
    ///
    /// The frame depends only on the plane, not on where a face lies in it or how its surface is parametrized: if a
    /// face moves within its plane because a dimension changes, the sketch stays, and a hole dimensioned to the origin
    /// stays where it was.
    ///
    /// The x axis switches at the threshold between parallel and tilted; only a face whose tilt crosses the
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

/// A point something passes through: the origin of the world, or a vertex, a point of a sketch, a construction point or
/// a point of a construction curve.
///
/// The origin is a value, not an object, as a base plane is: it never changes and needs neither a reference nor a name.
#[derive(Clone, Debug, PartialEq)]
pub enum PointChoice {
    /// The origin of the world.
    Origin,
    /// A vertex, a point of a sketch, a construction point or a point of a construction curve, resolved with
    /// [`crate::Need::One`].
    On(Reference),
}

impl PointChoice {
    /// The kinds of objects [`PointChoice::On`] takes.
    pub const KINDS: [EntityKind; 4] = [
        EntityKind::Vertex,
        EntityKind::SketchPoint,
        EntityKind::Point,
        EntityKind::CurvePoint,
    ];

    /// The reference of [`PointChoice::On`]; none for the origin.
    pub fn reference(&self) -> Option<&Reference> {
        match self {
            PointChoice::Origin => None,
            PointChoice::On(reference) => Some(reference),
        }
    }

    /// The reference of [`PointChoice::On`] to write, when it is refreshed; none for the origin.
    pub(crate) fn reference_mut(&mut self) -> Option<&mut Reference> {
        match self {
            PointChoice::Origin => None,
            PointChoice::On(reference) => Some(reference),
        }
    }

    /// The point chosen in `input`: the origin of the world, without calling `resolve`; or the point of the vertex, the
    /// point of a sketch, the construction point or the point of a construction curve the resolution `resolve` returns
    /// for the reference, of the kinds
    /// [`PointChoice::KINDS`] with [`crate::Need::One`].
    ///
    /// `resolve` lets the caller resolve the reference as it must: inside a regeneration through
    /// [`crate::Regeneration`], which notes the resolution for refreshing.
    ///
    /// # Preconditions
    /// The resolution `resolve` returns is that of this reference in `input`.
    ///
    /// # Errors
    /// Those of `resolve`; [`FeatureError::Sketch`] with [`pm_sketch::SketchError::LeavesFaces`] for a point of a
    /// Surface Sketch beyond its Faces.
    ///
    /// # Cost
    /// The resolution; O(1) for the point, on Faces that of [`crate::SketchPlace::point_in_space`].
    pub fn chosen(
        &self,
        input: &State,
        resolve: impl FnOnce(&Reference) -> Result<Resolution, FeatureError>,
    ) -> Result<Vec3, FeatureError> {
        let reference = match self {
            PointChoice::Origin => return Ok(Vec3::ZERO),
            PointChoice::On(reference) => reference,
        };
        let hit = resolve(reference)?.hits[0];
        Ok(input
            .point_of(hit)?
            .expect("a reference of the kinds of a point choice resolves to an object with a point"))
    }
}

/// The plane something stands on: a sketch lies on it, a construction plane is offset from it. One type serves both,
/// so that the choice of a plane is resolved in one place.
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

    /// The normal of the plane as the choice of a direction ([`AxisChoice`]), and whether that direction runs against
    /// the normal: a base plane as its base axis, against the normal for Front ([`BasePlane::normal_axis`]); a face or
    /// a construction plane as itself, which gives its normal.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{AxisChoice, BaseAxis, BasePlane, PlaneChoice};
    ///
    /// assert_eq!(PlaneChoice::Base(BasePlane::Front).normal_choice(), (AxisChoice::Base(BaseAxis::Y), true));
    /// assert_eq!(PlaneChoice::Base(BasePlane::Top).normal_choice(), (AxisChoice::Base(BaseAxis::Z), false));
    /// ```
    pub fn normal_choice(&self) -> (AxisChoice, bool) {
        match self {
            PlaneChoice::Base(plane) => {
                let (axis, against) = plane.normal_axis();
                (AxisChoice::Base(axis), against)
            }
            PlaneChoice::On(reference) => (AxisChoice::On(reference.clone()), false),
        }
    }

    /// The plane chosen in `input`:
    ///
    /// - **Base plane:** [`BasePlane::chosen`]; `resolve` is not called.
    /// - **Face or construction plane:** the resolution `resolve` returns for the reference, of kind
    ///   [`PlaneChoice::KINDS`] with [`crate::Need::One`], as [`ChosenPlane::of_located`] takes its plane.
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
    pub fn chosen(
        &self,
        input: &State,
        resolve: impl FnOnce(&Reference) -> Result<Resolution, FeatureError>,
    ) -> Result<ChosenPlane, FeatureError> {
        let reference = match self {
            PlaneChoice::Base(plane) => return Ok(plane.chosen()),
            PlaneChoice::On(reference) => reference,
        };
        ChosenPlane::of_located(input, resolve(reference)?.hits[0])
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
    fn the_nearest_base_plane_follows_the_largest_cosine_and_a_fixed_order_at_ties() {
        assert_eq!(BasePlane::nearest(-Vec3::Z), BasePlane::Top);
        assert_eq!(BasePlane::nearest(-Vec3::X), BasePlane::Right);
        assert_eq!(BasePlane::nearest(Vec3::Y), BasePlane::Front);
        let unit = |x, y, z| Vec3::new(x, y, z).normalized().expect("not zero");
        assert_eq!(BasePlane::nearest(unit(1.0, 0.0, 2.0)), BasePlane::Top);
        assert_eq!(BasePlane::nearest(unit(1.0, 1.0, 0.0)), BasePlane::Front);
        assert_eq!(BasePlane::nearest(unit(1.0, 0.0, 1.0)), BasePlane::Right);
        assert_eq!(BasePlane::nearest(unit(0.0, 1.0, 1.0)), BasePlane::Front);
        assert_eq!(BasePlane::nearest(unit(1.0, 1.0, 1.0)), BasePlane::Front);
    }

    #[test]
    fn three_points_give_a_plane_unless_they_lie_on_one_line() {
        let plane = ChosenPlane::through_points(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a plane");
        assert_eq!(plane.normal, -Vec3::Z, "the normal is (c - a) x (b - a)");
        assert!(plane.parallel_to_z);
        let flipped = ChosenPlane::through_points(Vec3::ZERO, Vec3::Y, Vec3::X).expect("a plane");
        assert_eq!(flipped.normal, Vec3::Z, "the order of the points turns it");
        let shifted = Vec3::new(1.0, 2.0, 3.0);
        let high = ChosenPlane::through_points(shifted, shifted + Vec3::X, shifted + Vec3::Y).expect("a plane");
        assert_eq!(high.origin, Vec3::new(0.0, 0.0, 3.0));
        assert_eq!(ChosenPlane::through_points(Vec3::ZERO, Vec3::X, Vec3::X * 2.0), None);
        assert_eq!(
            ChosenPlane::through_points(Vec3::ZERO, Vec3::X * 100.0, Vec3::X * 50.0 + Vec3::Y * 1e-9),
            None,
            "a point off the line by less than the resolution is on it"
        );
        assert_eq!(ChosenPlane::through_points(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO), None);
    }

    #[test]
    fn a_plane_between_parallel_planes_lies_halfway_with_the_normal_of_the_first() {
        let low = BasePlane::Top.chosen();
        let high = low.offset(10.0);
        let middle = low.between(&high, false);
        assert_eq!(middle.origin, Vec3::new(0.0, 0.0, 5.0));
        assert_eq!(middle.normal, Vec3::Z);
        let opposite = ChosenPlane::through(Vec3::new(0.0, 0.0, 10.0), -Vec3::Z, true);
        let other_way = opposite.between(&low, false);
        assert_eq!(
            (other_way.origin, other_way.normal),
            (Vec3::new(0.0, 0.0, 5.0), -Vec3::Z)
        );
    }

    #[test]
    fn a_plane_between_crossing_planes_bisects_them_through_their_line() {
        let top = ChosenPlane::through(Vec3::new(0.0, 0.0, 2.0), Vec3::Z, true);
        let right = ChosenPlane::through(Vec3::new(3.0, 0.0, 0.0), Vec3::X, false);
        let on_line = Vec3::new(3.0, 7.0, 2.0);
        for (other, expected) in [(false, Vec3::new(-1.0, 0.0, 1.0)), (true, Vec3::new(1.0, 0.0, 1.0))] {
            let middle = top.between(&right, other);
            let normal = expected.normalized().expect("not zero");
            assert!(middle.normal.dist(normal) < 1e-12, "{middle:?}");
            assert!((on_line - middle.origin).dot(middle.normal).abs() < 1e-12, "{middle:?}");
            assert!(!middle.parallel_to_z);
        }
    }

    #[test]
    fn the_place_of_a_plane_is_the_middle_of_the_feet_of_its_objects() {
        let plane = ChosenPlane::free(Vec3::new(0.0, 0.0, 4.0), Vec3::Z);
        assert_eq!(plane.place_about(&[]), None);
        assert_eq!(
            plane.place_about(&[Vec3::new(7.0, 8.0, 9.0)]),
            Some(PlanePlace {
                centre: Vec3::new(7.0, 8.0, 4.0),
                reach: 0.0
            }),
            "a single point"
        );
        let corners = [Vec3::new(10.0, 20.0, 0.0), Vec3::new(16.0, 28.0, 50.0)];
        let place = plane.place_about(&corners).expect("points");
        assert!(place.centre.dist(Vec3::new(13.0, 24.0, 4.0)) < 1e-12, "{place:?}");
        assert!((place.reach - 5.0).abs() < 1e-12, "{place:?}");
    }

    #[test]
    fn the_place_of_a_tilted_plane_lies_in_it() {
        let normal = Vec3::new(1.0, 2.0, 3.0).normalized().expect("not zero");
        let plane = ChosenPlane::free(Vec3::new(1.0, 1.0, 1.0), normal);
        let points = [Vec3::ZERO, Vec3::new(9.0, -4.0, 2.0), Vec3::new(-3.0, 5.0, 40.0)];
        let place = plane.place_about(&points).expect("points");
        assert!((place.centre - plane.origin).dot(normal).abs() < 1e-12, "{place:?}");
        for point in points {
            let foot = plane.foot(point);
            assert!((foot - plane.origin).dot(normal).abs() < 1e-12);
            assert!((foot - point).cross(normal).length() < 1e-12, "along the normal");
            assert!(foot.dist(place.centre) <= place.reach);
        }
    }

    #[test]
    fn the_point_of_a_choice_has_a_reference_only_on_an_object() {
        assert_eq!(PointChoice::Origin.reference(), None);
        let vertex = Reference::restore(
            EntityKind::Vertex,
            pm_naming::Name::numbered(None, pm_naming::Token::Sketch, 1),
        );
        assert_eq!(PointChoice::On(vertex.clone()).reference(), Some(&vertex));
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
