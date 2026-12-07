//! Sphere: rings of quads between two poles that are fans of triangles.

use std::f64::consts::PI;

use pm_geometry::Frame;
use pm_numerics::{Vec3, cos, sin};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::ops::round::{Blueprint, FACES_AROUND_MIN, POLE_FACES_MAX, add_ring, count_between};
use crate::ops::{FACES_PER_DIRECTION_MAX, Outcome, size};
use crate::source::GeometrySource;

/// The parameters of the tool Sphere.
///
/// The sphere is centred at the origin of its frame with its poles on the z axis, the north pole at the radius along +z.
/// It has `faces[0]` faces around the axis and `faces[1]` bands between the poles: the poles are the apexes of fans of
/// triangles, between the fans lie `faces[1] − 2` rings of quads, and the vertices of a ring are at equal angles, at the
/// polar angles π k / `faces[1]`. The faces face outward.
///
/// The size holds for the surface: the limit points of all vertices lie on the sphere of the radius; the cage lies inside
/// it at the poles and outside it elsewhere by the factor of its rings. Between the limit points the surface deviates from
/// the sphere by a fraction of the radius that the tests measure.
///
/// # Examples
/// ```
/// use pm_geometry::Frame;
/// use pm_subd::{Cage, CageOp, NoGeometry, SphereParameters};
///
/// let op = CageOp::Sphere(SphereParameters { frame: Frame::WORLD, radius: 10.0, faces: [8, 4] });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a sphere").cage;
/// // Two poles and three rings of 8 vertices; 8 faces in each of the 4 bands.
/// assert_eq!(cage.vertex_count(), 2 + 3 * 8);
/// assert_eq!(cage.face_count(), 4 * 8);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SphereParameters {
    /// The frame: the centre and the axis (z).
    pub frame: Frame,
    /// The radius, in millimetres; above the linear resolution.
    pub radius: f64,
    /// The number of faces around the axis ([`FACES_AROUND_MIN`] to [`POLE_FACES_MAX`]: the faces around a pole are the
    /// faces around a smooth vertex) and the number of bands between the poles (2 to
    /// [`FACES_PER_DIRECTION_MAX`]).
    pub faces: [u32; 2],
}

/// Runs the tool Sphere: adds the sphere to the cage as a component of its own. The faces are selected.
///
/// The faces are numbered with the fan at the north pole first, then the bands of quads from the north to the south, each
/// around from the vertex 0, then the fan at the south pole.
///
/// # Parameters
/// - `cage`: the cage the sphere is added to.
/// - `parameters`: the frame, the radius and the counts.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::SizeNotPositive`] for a radius that is not a finite number above the linear resolution;
/// [`CageError::CountOutOfRange`] for a count outside its range; [`CageError::PositionOutsideModel`] if the sphere leaves
/// the model space.
///
/// # Cost
/// The layout of the shape and one least-squares solve of the positions: O(faces) per round of the method of conjugate
/// gradients, about a hundred rounds at most at the counts of the tests.
pub(crate) fn run(
    cage: &Cage,
    parameters: &SphereParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let radius = size(parameters.radius, Parameter::Radius)?;
    let around = count_between(
        parameters.faces[0],
        Parameter::FacesAround,
        FACES_AROUND_MIN,
        POLE_FACES_MAX,
    )?;
    let bands = count_between(parameters.faces[1], Parameter::FacesAlong, 2, FACES_PER_DIRECTION_MAX)?;
    let mut blueprint = Blueprint::new();
    let north = blueprint.vertex(Vec3::new(0.0, 0.0, radius));
    let rings: Vec<Vec<usize>> = (1..bands)
        .map(|k| {
            let polar = PI * k as f64 / bands as f64;
            add_ring(&mut blueprint, radius * sin(polar), radius * cos(polar), around, 0.0)
        })
        .collect();
    let south = blueprint.vertex(Vec3::new(0.0, 0.0, -radius));
    for k in 0..around {
        let next = (k + 1) % around;
        blueprint.face(&[north, rings[0][k], rings[0][next]]);
    }
    for pair in rings.windows(2) {
        for k in 0..around {
            let next = (k + 1) % around;
            blueprint.face(&[pair[0][k], pair[1][k], pair[1][next], pair[0][next]]);
        }
    }
    let last = &rings[rings.len() - 1];
    for k in 0..around {
        let next = (k + 1) % around;
        blueprint.face(&[south, last[next], last[k]]);
    }
    blueprint.place(cage, &parameters.frame)
}
