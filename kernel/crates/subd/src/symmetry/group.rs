//! The group of a symmetry and its fundamental domain: the transforms of the group elements, the bounding planes of
//! the domain, and where a point lies relative to them.

use pm_geometry::{Frame, Plane};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, MODEL_EXTENT, Transform, Vec3, classify, compare_with_tolerance};

use crate::error::{CageError, Parameter};
use crate::symmetry::{MIRROR_PLANES_MAX, RADIAL_COUNT_MAX, RADIAL_COUNT_MIN};

/// Units of the last place of the larger coordinate that the distance of a point from a plane may be off by rounding,
/// and with it the distance a point snapped onto a plane may keep.
///
/// The distance (p − o) · n is three differences, three products and two sums of numbers of the size of the larger
/// coordinate; the snap subtracts the distance times the normal once more. Each operation is off by at most half a
/// unit of the last place of its result, so the sum of the errors stays below 8 units; 16 leaves the margin of a factor
/// of two for the point and the origin together.
pub const PLANE_ROUNDING_UNITS: f64 = 16.0;

/// The symmetry of a component, by what it does to space.
///
/// Invariant: a mirror symmetry has one to [`MIRROR_PLANES_MAX`] planes that are mutually perpendicular within the
/// linear resolution over the model space; a radial symmetry has a count of [`RADIAL_COUNT_MIN`] to
/// [`RADIAL_COUNT_MAX`] and a frame whose z axis is the axis and whose x axis points along the first half-plane of the
/// domain. Established by [`SymmetryKind::mirror`] and [`SymmetryKind::radial`], the only constructors.
#[derive(Clone, Debug, PartialEq)]
pub enum SymmetryKind {
    /// Mirror symmetry at up to three planes. The normal of each plane points into the fundamental domain: the domain
    /// is the intersection of the sides the normals point to.
    Mirror {
        /// The planes, the normal of each pointing to the side that is kept.
        planes: Vec<Plane>,
    },
    /// Radial symmetry about an axis: the group is the `count` turns by multiples of 2π / `count`.
    Radial {
        /// The axis and the start of the domain: the origin lies on the axis, the z axis is the axis, and the half-plane
        /// along the x axis is the first bounding half-plane. The domain is the wedge from it to its image under the turn
        /// by 2π / `count`, counter-clockwise looking against the axis.
        axis: Frame,
        /// The number of sectors, [`RADIAL_COUNT_MIN`] to [`RADIAL_COUNT_MAX`].
        count: u32,
    },
}

impl SymmetryKind {
    /// A mirror symmetry at the given planes.
    ///
    /// # Parameters
    /// - `planes`: one to [`MIRROR_PLANES_MAX`] planes, mutually perpendicular. The normal of each plane points to the
    ///   side that is kept.
    ///
    /// # Errors
    /// [`CageError::CountOutOfRange`] with [`Parameter::Planes`] for no plane or more than [`MIRROR_PLANES_MAX`];
    /// [`CageError::NotFinite`] with [`Parameter::Plane`] for a plane whose origin is not finite;
    /// [`CageError::PlanesNotPerpendicular`] if two planes are not perpendicular: their normals have a dot product
    /// above what the linear resolution allows over the whole model space.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    /// use pm_subd::{CageError, SymmetryKind};
    ///
    /// let plane = |z: Vec3| Plane::new(Frame::new(Vec3::ZERO, z, Vec3::Z).expect("a frame"));
    /// assert!(SymmetryKind::mirror(&[plane(Vec3::X), plane(Vec3::Y)]).is_ok());
    /// assert_eq!(SymmetryKind::mirror(&[plane(Vec3::X), plane(Vec3::X + Vec3::Y)]), Err(CageError::PlanesNotPerpendicular));
    /// ```
    pub fn mirror(planes: &[Plane]) -> Result<SymmetryKind, CageError> {
        if planes.is_empty() || planes.len() > MIRROR_PLANES_MAX {
            return Err(CageError::CountOutOfRange(Parameter::Planes));
        }
        if planes.iter().any(|plane| !plane.frame().origin().is_finite()) {
            return Err(CageError::NotFinite(Parameter::Plane));
        }
        for (k, first) in planes.iter().enumerate() {
            for second in &planes[k + 1..] {
                if !first
                    .frame()
                    .z()
                    .is_perpendicular_within(second.frame().z(), MODEL_EXTENT, LINEAR_RESOLUTION)
                {
                    return Err(CageError::PlanesNotPerpendicular);
                }
            }
        }
        Ok(SymmetryKind::Mirror {
            planes: planes.to_vec(),
        })
    }

    /// A radial symmetry about an axis.
    ///
    /// # Parameters
    /// - `axis`: the frame whose origin lies on the axis, whose z axis is the axis and whose x axis points along the
    ///   first bounding half-plane of the domain.
    /// - `count`: the number of sectors.
    ///
    /// # Errors
    /// [`CageError::CountOutOfRange`] with [`Parameter::Count`] for a count below [`RADIAL_COUNT_MIN`] or above
    /// [`RADIAL_COUNT_MAX`]; [`CageError::NotFinite`] with [`Parameter::Axis`] for an origin that is not finite.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{CageError, Parameter, SymmetryKind};
    ///
    /// assert!(SymmetryKind::radial(Frame::WORLD, 6).is_ok());
    /// assert_eq!(SymmetryKind::radial(Frame::WORLD, 1), Err(CageError::CountOutOfRange(Parameter::Count)));
    /// ```
    pub fn radial(axis: Frame, count: u32) -> Result<SymmetryKind, CageError> {
        if !(RADIAL_COUNT_MIN..=RADIAL_COUNT_MAX).contains(&count) {
            return Err(CageError::CountOutOfRange(Parameter::Count));
        }
        if !axis.origin().is_finite() {
            return Err(CageError::NotFinite(Parameter::Axis));
        }
        Ok(SymmetryKind::Radial { axis, count })
    }

    /// The group of the symmetry with its transforms and the bounding planes of its fundamental domain.
    ///
    /// # Cost
    /// O(size of the group) transforms.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::SymmetryKind;
    ///
    /// let group = SymmetryKind::radial(Frame::WORLD, 4).expect("four sectors").group();
    /// assert_eq!(group.size(), 4);
    /// ```
    pub fn group(&self) -> Group {
        match self {
            SymmetryKind::Mirror { planes } => Group::mirror(self.clone(), planes),
            SymmetryKind::Radial { axis, count } => Group::radial(self.clone(), axis, *count),
        }
    }
}

/// Where a point lies in the fundamental domain of a group.
///
/// Three-valued by the linear resolution: a point within it of a bounding plane (or of the axis) is on it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Site {
    /// Strictly beyond a bounding plane: outside the domain.
    Outside,
    /// Strictly inside the domain.
    Interior,
    /// A mirror symmetry: on the bounding planes whose bits are set (bit k for plane k); at least one bit.
    Planes(u32),
    /// A radial symmetry: on the axis.
    Axis,
    /// A radial symmetry: on the first bounding half-plane, off the axis.
    First,
    /// A radial symmetry: on the second bounding half-plane, off the axis.
    Second,
}

/// The group of a symmetry, its transforms and the bounding planes of its fundamental domain.
///
/// The elements are numbered 0 to `size` − 1, 0 the identity. For a mirror symmetry the element g is the product of
/// the reflections at the planes whose bits are set in g (the reflections commute, so the product is the bitwise
/// exclusive or of the numbers). For a radial symmetry the element g is the turn by g · 2π / count.
///
/// Invariant: `transforms` has `size` entries, `transforms[0]` is the identity; `bounds` are the planes the domain is
/// bounded by, normals pointing into the domain: the planes of a mirror symmetry, the first half-plane's plane and the
/// plane through the second half-plane of a radial symmetry (one plane for a count of 2, where the two half-planes
/// are the two halves of one plane). Established by [`SymmetryKind::group`].
///
/// # Cost
/// 96 bytes per element, plus the planes.
#[derive(Clone, Debug)]
pub struct Group {
    kind: SymmetryKind,
    transforms: Vec<Transform>,
    bounds: Vec<Plane>,
}

impl Group {
    fn mirror(kind: SymmetryKind, planes: &[Plane]) -> Group {
        let reflections: Vec<Transform> = planes
            .iter()
            .map(|plane| Transform::from_reflection(plane.frame().origin(), plane.frame().z()))
            .collect();
        let size = 1usize << planes.len();
        let mut transforms = Vec::with_capacity(size);
        transforms.push(Transform::IDENTITY);
        for element in 1..size {
            let lowest = element.trailing_zeros() as usize;
            let rest = element & (element - 1);
            transforms.push(transforms[rest].then(&reflections[lowest]));
        }
        Group {
            kind,
            transforms,
            bounds: planes.to_vec(),
        }
    }

    fn radial(kind: SymmetryKind, axis: &Frame, count: u32) -> Group {
        let sector = std::f64::consts::TAU / f64::from(count);
        let mut transforms = vec![Transform::IDENTITY];
        for element in 1..count {
            transforms.push(Transform::from_rotation_about(
                axis.origin(),
                axis.z(),
                f64::from(element) * sector,
            ));
        }
        // The angle increases along z × x: the points of the domain lie on that side of the first half-plane.
        let first = Frame::new(axis.origin(), axis.z().cross(axis.x()), axis.x())
            .expect("the normal of the first half-plane is perpendicular to its direction");
        let mut bounds = vec![Plane::new(first)];
        if count > RADIAL_COUNT_MIN {
            let turned = transforms[1].apply_direction(axis.x());
            let inward = -axis.z().cross(turned);
            let second = Frame::new(axis.origin(), inward, turned)
                .expect("the normal of the second half-plane is perpendicular to its direction");
            bounds.push(Plane::new(second));
        }
        Group {
            kind,
            transforms,
            bounds,
        }
    }

    /// The symmetry this is the group of.
    pub fn kind(&self) -> &SymmetryKind {
        &self.kind
    }

    /// The number of elements.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    /// use pm_subd::SymmetryKind;
    ///
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// assert_eq!(SymmetryKind::mirror(&[plane]).expect("one plane").group().size(), 2);
    /// ```
    pub fn size(&self) -> u32 {
        self.transforms.len() as u32
    }

    /// The transform of an element: the map from a source to its image.
    ///
    /// # Preconditions
    /// `element` < [`Group::size`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::SymmetryKind;
    ///
    /// // A quarter turn about the z axis takes the x axis to the y axis.
    /// let group = SymmetryKind::radial(Frame::WORLD, 4).expect("four sectors").group();
    /// assert!(group.transform(1).apply_point(Vec3::X).dist(Vec3::Y) < 1e-12);
    /// ```
    pub fn transform(&self, element: u32) -> &Transform {
        &self.transforms[element as usize]
    }

    /// The element that maps a point as `first` does and then as `second` does. The groups are abelian.
    ///
    /// # Preconditions
    /// Both are below [`Group::size`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::SymmetryKind;
    ///
    /// let group = SymmetryKind::radial(Frame::WORLD, 6).expect("six sectors").group();
    /// assert_eq!(group.product(4, 3), 1);
    /// assert_eq!(group.product(group.inverse(2), 2), 0);
    /// ```
    pub fn product(&self, first: u32, second: u32) -> u32 {
        match self.kind {
            SymmetryKind::Mirror { .. } => first ^ second,
            SymmetryKind::Radial { count, .. } => (first + second) % count,
        }
    }

    /// The element that undoes `element`.
    ///
    /// # Preconditions
    /// `element` < [`Group::size`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::SymmetryKind;
    ///
    /// let group = SymmetryKind::radial(Frame::WORLD, 5).expect("five sectors").group();
    /// assert_eq!(group.inverse(2), 3);
    /// assert_eq!(group.inverse(0), 0);
    /// ```
    pub fn inverse(&self, element: u32) -> u32 {
        match self.kind {
            SymmetryKind::Mirror { .. } => element,
            SymmetryKind::Radial { count, .. } => (count - element) % count,
        }
    }

    /// True if the element reverses the orientation of space: a reflection or a product of an odd number of them. The
    /// faces of an image under such an element run the other way round.
    ///
    /// # Preconditions
    /// `element` < [`Group::size`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::SymmetryKind;
    ///
    /// // A turn keeps the orientation of space.
    /// let group = SymmetryKind::radial(Frame::WORLD, 3).expect("three sectors").group();
    /// assert!(!group.reverses_orientation(1));
    /// ```
    pub fn reverses_orientation(&self, element: u32) -> bool {
        match self.kind {
            SymmetryKind::Mirror { .. } => element.count_ones() % 2 == 1,
            SymmetryKind::Radial { .. } => false,
        }
    }

    /// True if a face with these corners coincides with an image of a face of the domain, or of itself, and so does not
    /// belong to the domain.
    ///
    /// Under a reflection at a bounding plane a face that lies in the plane is mapped onto itself, reversed. Under the
    /// turns of a radial symmetry a face in the first half-plane is a face like any other, but a face in the second
    /// half-plane is the turn of a face in the first: the first half-plane holds the faces that lie in the seam, and the
    /// expansion makes the others.
    ///
    /// # Parameters
    /// - `corners`: the positions of the corners of the face.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    /// use pm_subd::SymmetryKind;
    ///
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// let mirror = SymmetryKind::mirror(&[plane]).expect("one plane").group();
    /// let in_plane = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 1.0, 1.0)];
    /// assert!(mirror.face_is_an_image(&in_plane));
    /// // For three sectors the first half-plane is along +x: a face in it is a face of the domain, one in the second is not.
    /// let turn = SymmetryKind::radial(Frame::WORLD, 3).expect("three sectors").group();
    /// let in_first = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 1.0)];
    /// assert!(!turn.face_is_an_image(&in_first));
    /// let second = turn.transform(1);
    /// let in_second = in_first.map(|p| second.apply_point(p));
    /// assert!(turn.face_is_an_image(&in_second));
    /// ```
    pub fn face_is_an_image(&self, corners: &[Vec3]) -> bool {
        let within = |plane: &Plane| {
            corners
                .iter()
                .all(|&corner| classify(signed_distance(plane, corner), LINEAR_RESOLUTION) == Comparison::Within)
        };
        match &self.kind {
            SymmetryKind::Mirror { .. } => self.bounds.iter().any(within),
            SymmetryKind::Radial { .. } => {
                let second = self.bounds.get(1).unwrap_or(&self.bounds[0]);
                within(second) && corners.iter().any(|&corner| self.site(corner) == Site::Second)
            }
        }
    }

    /// The bounding planes of the fundamental domain, normals pointing into it.
    pub fn bounds(&self) -> &[Plane] {
        &self.bounds
    }

    /// Where a point lies relative to the fundamental domain.
    ///
    /// # Parameters
    /// - `point`: the point, in model space.
    ///
    /// # Returns
    /// [`Site::Outside`] if it lies strictly beyond a bounding plane. A mirror symmetry otherwise gives the planes it is
    /// within the linear resolution of; a radial symmetry [`Site::Axis`] within the linear resolution of the axis,
    /// else [`Site::First`] or [`Site::Second`] within it of the plane of that half-plane (for a count of 2 the sign of
    /// the distance along the first half-plane tells which half of the one plane), else [`Site::Interior`].
    ///
    /// # Cost
    /// O(planes), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Site, SymmetryKind};
    ///
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// let group = SymmetryKind::mirror(&[plane]).expect("one plane").group();
    /// assert_eq!(group.site(Vec3::new(2.0, 0.0, 0.0)), Site::Interior);
    /// assert_eq!(group.site(Vec3::new(1e-7, 3.0, 0.0)), Site::Planes(1));
    /// assert_eq!(group.site(Vec3::new(-2.0, 0.0, 0.0)), Site::Outside);
    /// ```
    pub fn site(&self, point: Vec3) -> Site {
        match &self.kind {
            SymmetryKind::Mirror { .. } => {
                let mut on = 0u32;
                for (k, plane) in self.bounds.iter().enumerate() {
                    match classify(signed_distance(plane, point), LINEAR_RESOLUTION) {
                        Comparison::Less => return Site::Outside,
                        Comparison::Within => on |= 1 << k,
                        Comparison::Greater => {}
                    }
                }
                if on == 0 { Site::Interior } else { Site::Planes(on) }
            }
            SymmetryKind::Radial { axis, .. } => {
                let from_origin = point - axis.origin();
                let radial = from_origin - axis.z() * from_origin.dot(axis.z());
                if classify(radial.length(), LINEAR_RESOLUTION) != Comparison::Greater {
                    return Site::Axis;
                }
                let first = classify(signed_distance(&self.bounds[0], point), LINEAR_RESOLUTION);
                let second = self
                    .bounds
                    .get(1)
                    .map(|plane| classify(signed_distance(plane, point), LINEAR_RESOLUTION));
                if first == Comparison::Less || second == Some(Comparison::Less) {
                    return Site::Outside;
                }
                if first == Comparison::Within {
                    // For two sectors the plane carries both half-planes; away from the axis the side along the first
                    // half-plane decides.
                    if self.bounds.len() == 1
                        && classify(from_origin.dot(axis.x()), LINEAR_RESOLUTION) == Comparison::Less
                    {
                        return Site::Second;
                    }
                    return Site::First;
                }
                if second == Some(Comparison::Within) {
                    return Site::Second;
                }
                Site::Interior
            }
        }
    }

    /// The element that gives the image of a vertex at `site` the same place as a smaller element: the images of a
    /// vertex on a bounding plane under the reflection at it are the vertex itself, so the images 0 and 2^k of a
    /// vertex on plane k are one. A vertex on the axis is its own image under every turn.
    ///
    /// # Parameters
    /// - `site`: where the vertex lies.
    /// - `element`: the group element.
    ///
    /// # Returns
    /// The smallest element that maps the vertex to the same place as `element` does.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Site, SymmetryKind};
    ///
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// let group = SymmetryKind::mirror(&[plane]).expect("one plane").group();
    /// assert_eq!(group.canonical(Site::Planes(1), 1), 0);
    /// assert_eq!(group.canonical(Site::Interior, 1), 1);
    /// ```
    pub fn canonical(&self, site: Site, element: u32) -> u32 {
        match site {
            Site::Planes(on) => element & !on,
            Site::Axis => 0,
            Site::Outside | Site::Interior | Site::First | Site::Second => element,
        }
    }

    /// The point put exactly onto what it lies on within the linear resolution: onto each bounding plane it is on, onto
    /// the axis, onto the plane of the first half-plane. A point strictly inside, outside or on the second half-plane
    /// stays as it is: the second half-plane is placed by its partner.
    ///
    /// # Parameters
    /// - `site`: where the point lies ([`Group::site`]).
    /// - `point`: the point.
    ///
    /// # Cost
    /// O(planes), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    /// use pm_subd::SymmetryKind;
    ///
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// let group = SymmetryKind::mirror(&[plane]).expect("one plane").group();
    /// let point = Vec3::new(3e-6, 2.0, 1.0);
    /// assert_eq!(group.snapped(group.site(point), point), Vec3::new(0.0, 2.0, 1.0));
    /// ```
    pub fn snapped(&self, site: Site, point: Vec3) -> Vec3 {
        match (site, &self.kind) {
            (Site::Planes(on), SymmetryKind::Mirror { .. }) => {
                let mut snapped = point;
                for (k, plane) in self.bounds.iter().enumerate() {
                    if on & (1 << k) != 0 {
                        snapped = snapped - plane.frame().z() * signed_distance(plane, snapped);
                    }
                }
                snapped
            }
            (Site::Axis, SymmetryKind::Radial { axis, .. }) => {
                axis.origin() + axis.z() * (point - axis.origin()).dot(axis.z())
            }
            (Site::First, SymmetryKind::Radial { .. }) => {
                point - self.bounds[0].frame().z() * signed_distance(&self.bounds[0], point)
            }
            _ => point,
        }
    }

    /// The point as it is after a move of a vertex that was at `site`: a vertex stays on what it lies on. It is put onto
    /// each bounding plane it was on, onto the axis, onto the plane of the half-plane it was on (the second half-plane
    /// included): a displacement along a plane normal is dropped, and on a half-plane the distance from the axis and the
    /// position along it change, not the angle.
    ///
    /// # Parameters
    /// - `site`: where the vertex was before the move ([`Group::site`]).
    /// - `point`: where the move took it.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Site, SymmetryKind};
    ///
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// let group = SymmetryKind::mirror(&[plane]).expect("one plane").group();
    /// // A vertex on the plane keeps its x; the rest of the move stays.
    /// let moved = Vec3::new(0.5, 2.0, 3.0);
    /// assert_eq!(group.constrained(Site::Planes(1), moved), Vec3::new(0.0, 2.0, 3.0));
    /// assert_eq!(group.constrained(Site::Interior, moved), moved);
    /// ```
    pub fn constrained(&self, site: Site, point: Vec3) -> Vec3 {
        match (site, &self.kind) {
            (Site::Second, SymmetryKind::Radial { .. }) => {
                let plane = self.bounds.get(1).unwrap_or(&self.bounds[0]);
                point - plane.frame().z() * signed_distance(plane, point)
            }
            _ => self.snapped(site, point),
        }
    }

    /// True if the point lies exactly where [`Group::snapped`] would put it, up to rounding: its distance from each
    /// plane, or from the axis, it lies on is at most [`PLANE_ROUNDING_UNITS`] units of the last place of its larger
    /// coordinate. A point on the second half-plane is exact by its partner and counts as exact here.
    ///
    /// # Parameters
    /// - `site`: where the point lies ([`Group::site`]).
    /// - `point`: the point.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    /// use pm_subd::SymmetryKind;
    ///
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// let group = SymmetryKind::mirror(&[plane]).expect("one plane").group();
    /// let near = Vec3::new(3e-6, 2.0, 1.0);
    /// assert!(!group.is_exact(group.site(near), near));
    /// let snapped = group.snapped(group.site(near), near);
    /// assert!(group.is_exact(group.site(snapped), snapped));
    /// ```
    pub fn is_exact(&self, site: Site, point: Vec3) -> bool {
        let rounding = |scale: f64, distance: f64| {
            let bound = PLANE_ROUNDING_UNITS * f64::EPSILON * scale;
            compare_with_tolerance(distance.abs(), 0.0, bound) != Comparison::Greater
        };
        match (site, &self.kind) {
            (Site::Planes(on), SymmetryKind::Mirror { .. }) => self.bounds.iter().enumerate().all(|(k, plane)| {
                on & (1 << k) == 0
                    || rounding(
                        point.max_norm() + plane.frame().origin().max_norm(),
                        signed_distance(plane, point),
                    )
            }),
            (Site::Axis, SymmetryKind::Radial { axis, .. }) => {
                let from_origin = point - axis.origin();
                let radial = from_origin - axis.z() * from_origin.dot(axis.z());
                rounding(point.max_norm() + axis.origin().max_norm(), radial.length())
            }
            (Site::First, SymmetryKind::Radial { .. }) => rounding(
                point.max_norm() + self.bounds[0].frame().origin().max_norm(),
                signed_distance(&self.bounds[0], point),
            ),
            _ => true,
        }
    }
}

/// The signed distance of a point from a plane, positive on the side its normal points to.
pub(crate) fn signed_distance(plane: &Plane, point: Vec3) -> f64 {
    (point - plane.frame().origin()).dot(plane.frame().z())
}
