//! Quadball: a sphere of quads only, a subdivided cube pushed onto the sphere.

use pm_geometry::Frame;
use pm_numerics::{Vec3, sqrt};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::ops::cuboid::BoxSurface;
use crate::ops::round::Blueprint;
use crate::ops::{Outcome, count, size};
use crate::source::GeometrySource;

/// The parameters of the tool Quadball.
///
/// The quadball is centred at the origin of its frame. Its topology is that of a box of `faces` × `faces` × `faces`
/// quads: every vertex has valence 4, except the eight corners of the cube, which have valence 3. The vertices lie on the
/// sphere, each at the image of its place on the cube [-1, 1]³ under the map that spherifies the cube (below), so that the
/// quads have nearly equal areas. The faces face outward.
///
/// The size holds for the surface: the limit points of all vertices lie on the sphere of the radius. Between the limit
/// points the surface deviates from the sphere by a fraction of the radius that the tests measure.
///
/// The map takes a point (x, y, z) of the cube to (x √(1 − y²/2 − z²/2 + y² z²/3), y √(1 − z²/2 − x²/2 + z² x²/3), z √(1 −
/// x²/2 − y²/2 + x² y²/3)). It lands on the unit sphere (the sum of the squares of the three coordinates is 1 where one of
/// x, y, z is ±1), maps each face of the cube onto the sixth of the sphere around the same axis and each edge and corner
/// of the cube onto the point of the sphere in its direction, and distorts areas far less than the radial projection:
/// the quads of a ball are of nearly equal area. The numbers 2 and 3 are those of the map.
///
/// # Examples
/// ```
/// use pm_geometry::Frame;
/// use pm_subd::{Cage, CageOp, NoGeometry, QuadballParameters};
///
/// let op = CageOp::Quadball(QuadballParameters { frame: Frame::WORLD, radius: 10.0, faces: 2 });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a quadball").cage;
/// // The surface of a box of 2 × 2 × 2 quads: 6 sides of 4 faces, and 26 vertices.
/// assert_eq!(cage.face_count(), 24);
/// assert_eq!(cage.vertex_count(), 26);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QuadballParameters {
    /// The frame: the centre of the ball; the faces of the cube are perpendicular to its axes.
    pub frame: Frame,
    /// The radius, in millimetres; above the linear resolution.
    pub radius: f64,
    /// The number of faces per side of the cube, 1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX).
    pub faces: u32,
}

/// The point of the unit sphere a point of the cube [-1, 1]³ maps to.
///
/// # Preconditions
/// Every coordinate lies in [-1, 1].
fn spherified(cube: Vec3) -> Vec3 {
    let (x2, y2, z2) = (cube.x * cube.x, cube.y * cube.y, cube.z * cube.z);
    Vec3::new(
        cube.x * sqrt(1.0 - y2 / 2.0 - z2 / 2.0 + y2 * z2 / 3.0),
        cube.y * sqrt(1.0 - z2 / 2.0 - x2 / 2.0 + z2 * x2 / 3.0),
        cube.z * sqrt(1.0 - x2 / 2.0 - y2 / 2.0 + x2 * y2 / 3.0),
    )
}

/// Runs the tool Quadball: adds the ball to the cage as a component of its own. The faces are selected.
///
/// The vertices and faces are numbered as those of the tool Box.
///
/// # Parameters
/// - `cage`: the cage the ball is added to.
/// - `parameters`: the frame, the radius and the number of faces per side.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::SizeNotPositive`] for a radius that is not a finite number above the linear resolution;
/// [`CageError::CountOutOfRange`] for a count outside its range; [`CageError::PositionOutsideModel`] if the ball leaves
/// the model space.
///
/// # Cost
/// The layout of the shape and one least-squares solve of the positions: O(faces) per round of the method of conjugate
/// gradients, about a hundred rounds at most at the counts of the tests.
pub(crate) fn run(
    cage: &Cage,
    parameters: &QuadballParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let radius = size(parameters.radius, Parameter::Radius)?;
    let n = count(parameters.faces, Parameter::FacesAround)?;
    let surface = BoxSurface::new([n; 3]);
    let mut blueprint = Blueprint::new();
    let lattice = |i: usize| 2.0 * (i as f64 / n as f64) - 1.0;
    let vertices: Vec<usize> = surface
        .points
        .iter()
        .map(|&[i, j, k]| blueprint.vertex(spherified(Vec3::new(lattice(i), lattice(j), lattice(k))) * radius))
        .collect();
    for quad in &surface.faces {
        blueprint.face(&quad.map(|point| vertices[point]));
    }
    blueprint.place(cage, &parameters.frame)
}
