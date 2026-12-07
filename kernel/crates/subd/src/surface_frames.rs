//! The frames of the surface of a cage at its vertices and at a selection: where the manipulator of the tool Transform
//! stands, which way its axes point, and in which axes each vertex moves in the space Normal.
//!
//! **Rule.** A frame sits on the surface and takes its axes from it: its origin is a limit point, its z axis the normal
//! of the surface, its x axis the first direction of a preference list that is not along the normal, projected into the
//! normal plane. The list of a vertex is its first edge, then the axes of the world; the list of a selection is its
//! first selected edge, then the axes of the world. The y axis follows from the right-handedness.

use pm_geometry::Frame;
use pm_numerics::Vec3;

use crate::cage::{Cage, Element, Elements};
use crate::error::CageError;
use crate::ids::CageVertexId;
use crate::ops::extrude::mean_direction;
use crate::ops::limit::{layout_of, no_surface, surface_normal};
use crate::ops::support::{require_edges, require_faces, require_vertices};

/// The axes of the world, the last directions a frame takes its x axis from.
const WORLD_AXES: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];

/// What the surface says at a vertex: where it passes through it, its normal if it has one, and the direction of the
/// first edge of the vertex.
struct Sample {
    /// The limit point of the vertex.
    point: Vec3,
    /// The unit normal of the surface at the vertex ([`surface_normal`]); none where the surface has no direction.
    normal: Option<Vec3>,
    /// From the vertex to the other end of its first edge, in the cage.
    along: Vec3,
}

/// The right-handed frame at `origin` with the z axis along `normal`, whose x axis is the first of `hints` and then of the
/// axes of the world that is not along `normal`.
///
/// # Preconditions
/// `normal` is a unit vector.
fn frame_with(origin: Vec3, normal: Vec3, hints: &[Vec3]) -> Frame {
    hints
        .iter()
        .chain(WORLD_AXES.iter())
        .find_map(|&hint| Frame::new(origin, normal, hint))
        .expect("of the three axes of the world at most one is along a direction, so one of them gives an x axis")
}

impl Cage {
    /// The surface of the whole cage sampled at vertices of this cage: for a cage with symmetric components the vertex of
    /// the domain is sampled where the expanded surface passes through it.
    ///
    /// # Errors
    /// [`CageError::NoSurface`] where the cage has no surface; the errors of [`Cage::expansion`].
    ///
    /// # Cost
    /// The layout of the expanded cage (kept with its version), its surface (a conversion), and one evaluation per vertex
    /// and per cell of the vertex.
    fn samples(&self, vertices: &[CageVertexId]) -> Result<Vec<Sample>, CageError> {
        let expansion = self.expansion()?;
        let whole = expansion.cage();
        let layout = layout_of(whole)?;
        let complex = layout.surface(&whole.positions()).map_err(|error| no_surface(&error))?;
        let topology = whole.topology();
        Ok(vertices
            .iter()
            .map(|&vertex| {
                let Some(Element::Vertex(image)) = expansion.image(Element::Vertex(vertex), 0) else {
                    panic!("the expansion of a cage has the first image of each of its vertices, {vertex:?} has none");
                };
                let index = topology
                    .vertex_index(image)
                    .expect("the expanded cage holds the images of the vertices of its source");
                let neighbour = topology.vertex_id(topology.target(topology.outgoing(index)));
                Sample {
                    point: layout.limit_point(&complex, index),
                    normal: surface_normal(whole, &layout, &complex, index),
                    along: whole.vertex(neighbour).position() - whole.vertex(image).position(),
                }
            })
            .collect())
    }

    /// The frame of the surface at each vertex: its origin the limit point of the vertex, its z axis the normal of the
    /// surface there (where the surface has several normals the mean of those of its sectors, as the tool Thicken takes
    /// it), its x axis along the first edge of the vertex projected into the normal plane (the axes of the world where
    /// that is along the normal).
    ///
    /// The frames are those of the cage as it is: they differ from the frames after the vertices moved.
    ///
    /// # Parameters
    /// - `vertices`: vertices of the cage, each of the fundamental domain if the cage has symmetric components (the
    ///   frame is that of the vertex itself, not of an image).
    ///
    /// # Returns
    /// One frame per vertex, in the order of `vertices`.
    ///
    /// # Preconditions
    /// The cage holds the vertices.
    ///
    /// # Errors
    /// [`CageError::NoSurface`] where the cage has no surface; [`CageError::NoNormal`] for a vertex at which the surface
    /// has no direction at all.
    ///
    /// # Cost
    /// See `samples`: a conversion of the cage (the layout is kept with the version) and O(cells at the vertices).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, Cage, CageOp, NoGeometry, Placement, PlaneParameters};
    ///
    /// let op = CageOp::Plane(PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 2.0,
    ///     faces: [2, 2],
    /// });
    /// let plane = Cage::new().apply(&op, &NoGeometry).expect("a plane").cage;
    /// let vertex = plane.vertices().next().map(|(id, _)| id).expect("a vertex");
    /// let frames = plane.vertex_frames(&[vertex]).expect("a plane has a surface");
    /// // The plane lies in z = 0 and faces up.
    /// assert!(frames[0].z().dist(Vec3::Z) < 1e-12);
    /// assert!(frames[0].origin().z.abs() < 1e-12);
    /// ```
    pub fn vertex_frames(&self, vertices: &[CageVertexId]) -> Result<Vec<Frame>, CageError> {
        require_vertices(self, vertices);
        self.samples(vertices)?
            .iter()
            .zip(vertices)
            .map(|(sample, &vertex)| {
                let normal = sample.normal.ok_or(CageError::NoNormal(vertex))?;
                Ok(frame_with(sample.point, normal, &[sample.along]))
            })
            .collect()
    }

    /// The frame of a selection: its origin the centre of the limit points of its vertices, its z axis the mean of the
    /// normals of the surface at them (the z axis of the world where the normals cancel or the surface has none), its x
    /// axis along the first selected edge, from the limit point of its first end to that of its second, projected into the
    /// normal plane (the axes of the world where there is no edge or it is along the normal).
    ///
    /// # Parameters
    /// - `elements`: the selection; its vertices are the vertices of its elements ([`Cage::vertices_of`]). The first
    ///   edge is the first of `elements.edges`.
    ///
    /// # Preconditions
    /// The cage holds the elements.
    ///
    /// # Errors
    /// [`CageError::EmptySelection`] for a selection without a vertex; [`CageError::NoSurface`] where the cage has no
    /// surface.
    ///
    /// # Cost
    /// See [`Cage::vertex_frames`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, Cage, CageOp, Elements, NoGeometry, Placement, PlaneParameters};
    ///
    /// let op = CageOp::Plane(PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 2.0,
    ///     faces: [2, 2],
    /// });
    /// let plane = Cage::new().apply(&op, &NoGeometry).expect("a plane").cage;
    /// let face = plane.faces().next().map(|(id, _)| id).expect("a face");
    /// let selection = Elements { faces: vec![face], ..Elements::default() };
    /// let frame = plane.selection_frame(&selection).expect("a plane has a surface");
    /// assert!(frame.z().dist(Vec3::Z) < 1e-12);
    /// // Without an edge the x axis is the x axis of the world.
    /// assert!(frame.x().dist(Vec3::X) < 1e-12);
    /// ```
    pub fn selection_frame(&self, elements: &Elements) -> Result<Frame, CageError> {
        let Elements { vertices, edges, faces } = elements;
        require_vertices(self, vertices);
        require_edges(self, edges);
        require_faces(self, faces);
        let all = self.vertices_of(elements);
        if all.is_empty() {
            return Err(CageError::EmptySelection);
        }
        let samples = self.samples(&all)?;
        let sum = samples.iter().fold(Vec3::ZERO, |sum, sample| sum + sample.point);
        let origin = sum * (1.0 / samples.len() as f64);
        let normals: Vec<Vec3> = samples.iter().filter_map(|sample| sample.normal).collect();
        let mean = normals.iter().fold(Vec3::ZERO, |sum, &normal| sum + normal);
        let normal = mean_direction(mean, normals.len().max(1)).unwrap_or(Vec3::Z);
        let point_of = |vertex: CageVertexId| {
            let at = all
                .binary_search(&vertex)
                .expect("the vertices of an edge are vertices of the selection");
            samples[at].point
        };
        let hint: Vec<Vec3> = edges
            .first()
            .map(|&edge| {
                let [from, to] = self.edge(edge).vertices();
                point_of(to) - point_of(from)
            })
            .into_iter()
            .collect();
        Ok(frame_with(origin, normal, &hint))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_x_axis_is_the_first_hint_that_is_not_along_the_normal() {
        let along_normal = Vec3::new(0.0, 0.0, 3.0);
        let frame = frame_with(Vec3::ZERO, Vec3::Z, &[along_normal, Vec3::new(0.0, 2.0, 5.0), Vec3::X]);
        assert!(frame.x().dist(Vec3::Y) < 1e-12, "{:?}", frame.x());
        assert!(frame.z().dist(Vec3::Z) < 1e-12);
    }

    #[test]
    fn without_a_usable_hint_the_axes_of_the_world_decide_in_their_order() {
        let frame = frame_with(Vec3::ZERO, Vec3::Z, &[Vec3::ZERO]);
        assert!(frame.x().dist(Vec3::X) < 1e-12, "a zero hint is none: {:?}", frame.x());
        // A normal along x: the x axis of the world is along it, the y axis is the first that is not.
        let sideways = frame_with(Vec3::ZERO, Vec3::X, &[]);
        assert!(sideways.x().dist(Vec3::Y) < 1e-12, "{:?}", sideways.x());
        assert!(sideways.y().dist(Vec3::Z) < 1e-12, "{:?}", sideways.y());
    }
}
