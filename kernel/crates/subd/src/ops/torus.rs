//! Torus: a closed torus of quads.

use std::f64::consts::TAU;

use pm_geometry::Frame;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_with_tolerance, cos, sin};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::ops::round::{Blueprint, FACES_AROUND_MIN, count_between};
use crate::ops::{FACES_PER_DIRECTION_MAX, Outcome, size};
use crate::source::GeometrySource;

/// The parameters of the tool Torus.
///
/// The torus is centred at the origin of its frame with its axis along z: a tube of the minor radius around the circle of
/// the major radius in the plane z = 0. It has `faces[0]` faces around the axis and `faces[1]` faces around the tube, a
/// grid of quads closed in both directions, every vertex of valence 4. The faces face outward.
///
/// The size holds for the surface: the limit points of all vertices lie on the torus. Between them the surface deviates
/// from the torus by a fraction of the minor radius that the tests measure.
///
/// # Examples
/// ```
/// use pm_geometry::Frame;
/// use pm_subd::{Cage, CageOp, NoGeometry, TorusParameters};
///
/// let op = CageOp::Torus(TorusParameters {
///     frame: Frame::WORLD,
///     major_radius: 20.0,
///     minor_radius: 5.0,
///     faces: [8, 6],
/// });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a torus").cage;
/// assert_eq!(cage.face_count(), 8 * 6);
/// assert!(cage.signed_volume() > 0.0);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorusParameters {
    /// The frame: the centre and the axis (z).
    pub frame: Frame,
    /// The radius of the circle the tube runs along, in millimetres; above the linear resolution.
    pub major_radius: f64,
    /// The radius of the tube, in millimetres; above the linear resolution and below the major radius by more than the
    /// linear resolution, so that the torus does not touch its own axis.
    pub minor_radius: f64,
    /// The number of faces around the axis and around the tube, each [`FACES_AROUND_MIN`] to
    /// [`FACES_PER_DIRECTION_MAX`].
    pub faces: [u32; 2],
}

/// Runs the tool Torus: adds the torus to the cage as a component of its own. The faces are selected.
///
/// The vertices are numbered by their place around the axis, then around the tube; the faces likewise.
///
/// # Parameters
/// - `cage`: the cage the torus is added to.
/// - `parameters`: the frame, the radii and the counts.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::SizeNotPositive`] for a radius that is not a finite number above the linear resolution;
/// [`CageError::ValueOutOfRange`] with [`Parameter::MinorRadius`] for a tube that is not thinner than the circle it runs
/// along; [`CageError::CountOutOfRange`] for a count outside its range; [`CageError::PositionOutsideModel`] if the torus
/// leaves the model space.
///
/// # Cost
/// The layout of the shape and one least-squares solve of the positions: O(faces) per round of the method of conjugate
/// gradients, about a hundred rounds at most at the counts of the tests.
pub(crate) fn run(
    cage: &Cage,
    parameters: &TorusParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let major = size(parameters.major_radius, Parameter::Radius)?;
    let minor = size(parameters.minor_radius, Parameter::MinorRadius)?;
    if compare_with_tolerance(minor, major, LINEAR_RESOLUTION) != Comparison::Less {
        return Err(CageError::ValueOutOfRange(Parameter::MinorRadius));
    }
    let around = count_between(
        parameters.faces[0],
        Parameter::FacesAround,
        FACES_AROUND_MIN,
        FACES_PER_DIRECTION_MAX,
    )?;
    let tube = count_between(
        parameters.faces[1],
        Parameter::FacesAlong,
        FACES_AROUND_MIN,
        FACES_PER_DIRECTION_MAX,
    )?;
    let mut blueprint = Blueprint::new();
    let mut vertices = Vec::with_capacity(around * tube);
    for i in 0..around {
        let theta = TAU * i as f64 / around as f64;
        for j in 0..tube {
            let phi = TAU * j as f64 / tube as f64;
            let radius = major + minor * cos(phi);
            vertices.push(blueprint.vertex(Vec3::new(radius * cos(theta), radius * sin(theta), minor * sin(phi))));
        }
    }
    let at = |i: usize, j: usize| vertices[(i % around) * tube + j % tube];
    for i in 0..around {
        for j in 0..tube {
            blueprint.face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    blueprint.place(cage, &parameters.frame)
}
