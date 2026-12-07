//! Measuring the cage: the positions of its elements by dense index, the normal of a face, the directions in a face
//! that the tools that offset edges move along.

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify};

use crate::cage::Cage;
use crate::ids::{FaceIndex, HalfEdgeIndex, VertexIndex};

impl Cage {
    /// The position of a vertex by its dense index in the topology of this cage.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the vertex.
    ///
    /// # Preconditions
    /// The cage is valid and `vertex` belongs to its topology.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, Cage, CageOp, NoGeometry, Placement, PlaneParameters, VertexIndex};
    ///
    /// let parameters = PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 3.0,
    ///     faces: [1, 1],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Plane(parameters), &NoGeometry).expect("a plane").cage;
    /// assert_eq!(cage.position_at(VertexIndex::from_at(0)), Vec3::ZERO);
    /// ```
    pub fn position_at(&self, vertex: VertexIndex) -> Vec3 {
        self.vertex(self.topology().vertex_id(vertex)).position()
    }

    /// The area vector of a face: its normal, whose length is the area of the face (see
    /// [`Vec3::area_vector`]).
    ///
    /// # Parameters
    /// - `face`: the dense index of the face.
    ///
    /// # Preconditions
    /// The cage is valid and `face` belongs to its topology.
    ///
    /// # Cost
    /// O(sides of the face), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, Cage, CageOp, FaceIndex, NoGeometry, Placement, PlaneParameters};
    ///
    /// let parameters = PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 3.0,
    ///     faces: [1, 1],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Plane(parameters), &NoGeometry).expect("a plane").cage;
    /// // A face of 2 × 3 facing +z.
    /// assert_eq!(cage.face_area_vector(FaceIndex::from_at(0)), Vec3::new(0.0, 0.0, 6.0));
    /// ```
    pub fn face_area_vector(&self, face: FaceIndex) -> Vec3 {
        let topology = self.topology();
        Vec3::area_vector(topology.face_vertices(face).map(|v| self.position_at(v)))
    }

    /// The unit normal of a face, the direction its corners run counter-clockwise about.
    ///
    /// # Parameters
    /// - `face`: the dense index of the face.
    ///
    /// # Returns
    /// The normal; empty if the face has no area within the linear resolution times its perimeter (a sliver whose width
    /// is below the linear resolution has no direction that is measured).
    ///
    /// # Preconditions
    /// The cage is valid and `face` belongs to its topology.
    ///
    /// # Cost
    /// O(sides of the face), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, Cage, CageOp, FaceIndex, NoGeometry, Placement, PlaneParameters};
    ///
    /// let parameters = PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 3.0,
    ///     faces: [1, 1],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Plane(parameters), &NoGeometry).expect("a plane").cage;
    /// assert_eq!(cage.face_normal(FaceIndex::from_at(0)), Some(Vec3::Z));
    /// ```
    pub fn face_normal(&self, face: FaceIndex) -> Option<Vec3> {
        let topology = self.topology();
        let area = self.face_area_vector(face);
        let corners: Vec<Vec3> = topology.face_vertices(face).map(|v| self.position_at(v)).collect();
        match classify(area.length(), LINEAR_RESOLUTION * Vec3::perimeter(&corners)) {
            Comparison::Greater => area.normalized(),
            Comparison::Within | Comparison::Less => None,
        }
    }

    /// The direction into a face perpendicular to one of its sides, in the plane of the face: the unit vector that
    /// leaves the side towards the inside of the face.
    ///
    /// # Parameters
    /// - `half_edge`: the side, as a half-edge of the face; the inside is on its left, seen from the normal of the face.
    ///
    /// # Returns
    /// The direction; empty if the face has no normal or the side has no length.
    ///
    /// # Preconditions
    /// The cage is valid and `half_edge` belongs to its topology.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, Cage, CageOp, HalfEdgeIndex, NoGeometry, Placement, PlaneParameters};
    ///
    /// let parameters = PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 3.0,
    ///     faces: [1, 1],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Plane(parameters), &NoGeometry).expect("a plane").cage;
    /// // The first side runs along +x on the bottom: the inside is +y.
    /// assert_eq!(cage.inward_direction(HalfEdgeIndex::from_at(0)), Some(Vec3::Y));
    /// ```
    pub fn inward_direction(&self, half_edge: HalfEdgeIndex) -> Option<Vec3> {
        let topology = self.topology();
        let normal = self.face_normal(topology.face(half_edge))?;
        let along = self.position_at(topology.target(half_edge)) - self.position_at(topology.origin(half_edge));
        normal.cross(along).normalized()
    }
}

/// True if the polygon through `corners` has an area along `normal` that exceeds the linear resolution times its
/// perimeter: it still faces the way `normal` does, and is not a sliver. Used to find out whether moving the corners of a
/// face turned it over.
///
/// # Parameters
/// - `corners`: the corners of the polygon in order.
/// - `normal`: a unit vector, the direction the polygon is to face.
pub(crate) fn has_area_along(corners: &[Vec3], normal: Vec3) -> bool {
    let area = Vec3::area_vector(corners.iter().copied()).dot(normal);
    classify(area, LINEAR_RESOLUTION * Vec3::perimeter(corners)) == Comparison::Greater
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

    use super::has_area_along;
    use crate::test_support::{cube, grid, grid_with};
    use crate::{FaceIndex, HalfEdgeIndex, VertexIndex};

    #[test]
    fn a_polygon_has_area_along_the_direction_it_faces_and_not_against_it_or_as_a_sliver() {
        let square = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y];
        assert!(has_area_along(&square, Vec3::Z));
        assert!(!has_area_along(&square, -Vec3::Z));
        assert!(!has_area_along(&square, Vec3::X), "seen edge-on it has none");
        let reversed: Vec<Vec3> = square.iter().rev().copied().collect();
        assert!(!has_area_along(&reversed, Vec3::Z));
        // A sliver of a width below the linear resolution times its length.
        let sliver = [
            Vec3::ZERO,
            Vec3::X,
            Vec3::new(1.0, 1e-9, 0.0),
            Vec3::new(0.0, 1e-9, 0.0),
        ];
        assert!(!has_area_along(&sliver, Vec3::Z));
    }

    #[test]
    fn the_area_vector_and_normal_of_a_face_follow_its_corners() {
        let cage = grid_with(1, 1, |i, j| Vec3::new(2.0 * i as f64, 3.0 * j as f64, 0.0));
        assert_eq!(cage.face_area_vector(FaceIndex::from_at(0)), Vec3::new(0.0, 0.0, 6.0));
        assert_eq!(cage.face_normal(FaceIndex::from_at(0)), Some(Vec3::Z));
        // The faces of the cube point outward.
        let cube = cube();
        for f in 0..cube.face_count() {
            let face = FaceIndex::from_at(f);
            let middle = cube
                .topology()
                .face_vertices(face)
                .map(|v| cube.position_at(v))
                .fold(Vec3::ZERO, |sum, p| sum + p)
                * 0.25;
            assert!(cube.face_normal(face).expect("a normal").dot(middle) > 0.0);
        }
    }

    #[test]
    fn a_face_with_no_area_has_no_normal() {
        let flat = grid_with(1, 1, |i, j| Vec3::new(i as f64, 0.0, 0.0 * j as f64));
        assert_eq!(flat.face_normal(FaceIndex::from_at(0)), None);
        // A sliver narrower than the linear resolution has none either.
        let sliver = grid_with(1, 1, |i, j| Vec3::new(i as f64, 1e-9 * j as f64, 0.0));
        assert_eq!(sliver.face_normal(FaceIndex::from_at(0)), None);
        assert_eq!(sliver.inward_direction(HalfEdgeIndex::from_at(0)), None);
    }

    #[test]
    fn the_inward_direction_is_in_the_face_and_perpendicular_to_the_side() {
        let cage = grid(1, 1, |_, _| 0.0);
        let topology = cage.topology();
        let expected = [Vec3::Y, -Vec3::X, -Vec3::Y, Vec3::X];
        for (k, half_edge) in topology.face_half_edges(FaceIndex::from_at(0)).enumerate() {
            assert_eq!(cage.inward_direction(half_edge), Some(expected[k]), "{k}");
        }
        // A tilted face: the direction lies in its plane.
        let tilted = grid_with(1, 1, |i, j| Vec3::new(i as f64, j as f64, i as f64));
        let h = HalfEdgeIndex::from_at(0);
        let inward = tilted.inward_direction(h).expect("a direction");
        let normal = tilted.face_normal(FaceIndex::from_at(0)).expect("a normal");
        assert!(inward.dot(normal).abs() < 1e-12);
        let side = tilted.position_at(VertexIndex::from_at(1)) - tilted.position_at(VertexIndex::from_at(0));
        assert!(inward.dot(side).abs() < 1e-12);
        assert!((inward.length() - 1.0).abs() < 1e-12);
    }
}
