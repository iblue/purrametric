//! Disc: an open disc of quads, with a grid (or, for the smallest ring, a triangle) in the middle or a hole.

use pm_geometry::Frame;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, classify, compare_with_tolerance};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::ops::round::{Blueprint, DiscShape, Facing, add_disc, centre_phase, faces_around, rings};
use crate::ops::{Outcome, size};
use crate::source::GeometrySource;

/// The parameters of the tool Disc.
///
/// The disc lies in the plane z = 0 of its frame with its centre at the origin of the frame, and faces along the z axis.
/// It is a ring of `rings` rings of quads, `faces_around` faces around, between a grid of quads in the middle and the
/// circle of the radius, or between the circle of the hole and the circle of the radius where `inner_radius` is above 0.
/// Without a hole an odd number of faces around leaves one edge of the circle that the grid has no edge for: the first
/// ring has a triangle on it, whose apex is a vertex of the grid; a ring of 3 faces has a triangle for its middle. For
/// even faces around every vertex has valence 3 or 4 ([`add_disc`] shows the layout), for odd ones the apex has valence 4
/// or 5.
///
/// The size holds for the surface: the limit points of the vertices lie in the plane and the limit points of the vertices
/// of the circles on the circles (the cage lies outside the outer circle, which is the boundary of the surface, by the
/// factor 6 / (4 + 2 cos(2π / m)) for m faces around). Between two limit points the surface deviates from the circle by a
/// fraction of the radius that the tests measure.
///
/// # Examples
/// ```
/// use pm_geometry::Frame;
/// use pm_subd::{Cage, CageOp, DiscParameters, NoGeometry};
///
/// let parameters = DiscParameters {
///     frame: Frame::WORLD,
///     radius: 10.0,
///     inner_radius: 0.0,
///     faces_around: 8,
///     rings: 1,
/// };
/// let cage = Cage::new().apply(&CageOp::Disc(parameters), &NoGeometry).expect("a disc").cage;
/// // A grid of 2 × 2 faces in the middle and one ring of 8 faces around it.
/// assert_eq!(cage.face_count(), 4 + 8);
///
/// // An odd number of faces around has the grid of the even number below it and one triangle in its first ring.
/// let odd = CageOp::Disc(DiscParameters { faces_around: 9, ..parameters });
/// let cage = Cage::new().apply(&odd, &NoGeometry).expect("a disc").cage;
/// assert_eq!(cage.face_count(), 4 + 9);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DiscParameters {
    /// The frame: the plane of the disc and its centre.
    pub frame: Frame,
    /// The radius of the outer circle, in millimetres; above the linear resolution.
    pub radius: f64,
    /// The radius of the hole, in millimetres; 0 for a disc without a hole. Below the radius by more than the linear
    /// resolution.
    pub inner_radius: f64,
    /// The number of faces around: 3 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX).
    pub faces_around: u32,
    /// The number of rings of quads between the middle (the grid or the hole) and the outer circle: 1 to
    /// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX).
    pub rings: u32,
}

/// Runs the tool Disc: adds the disc to the cage as a component of its own.
///
/// The faces are numbered with the grid first, row by row, then ring by ring from the middle out, each ring around from
/// the vertex 0 of the circle; the faces are selected.
///
/// # Parameters
/// - `cage`: the cage the disc is added to.
/// - `parameters`: the frame, the radii and the counts.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::SizeNotPositive`] for a radius that is not a finite number above the linear resolution;
/// [`CageError::ValueOutOfRange`] with [`Parameter::InnerRadius`] for a hole that is negative, not finite or not smaller
/// than the radius; [`CageError::CountOutOfRange`] for a count outside its range;
/// [`CageError::PositionOutsideModel`] if the disc leaves the model space.
///
/// # Cost
/// The embedding of the net of the disc, the layout of the shape and one least-squares solve of the positions: O(faces)
/// per round of the method of conjugate gradients, about a hundred rounds at most at the counts of the tests; the solve
/// moves nothing but rounding, since the embedding is its start and has its limit points at the nominal places.
pub(crate) fn run(
    cage: &Cage,
    parameters: &DiscParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let radius = size(parameters.radius, Parameter::Radius)?;
    let hole = hole(parameters.inner_radius, radius)?;
    let around = faces_around(parameters.faces_around)?;
    let rings = rings(parameters.rings)?;
    let phase = if hole.is_none() { centre_phase(around) } else { 0.0 };
    let mut blueprint = Blueprint::new();
    let shape = DiscShape {
        radius,
        hole,
        rings,
        z: 0.0,
        facing: Facing::Up,
        around,
        phase,
    };
    add_disc(&mut blueprint, &shape, None, &|p| p);
    blueprint.place(cage, &parameters.frame)
}

/// The radius of the hole of a disc, or nothing where there is none.
///
/// # Errors
/// [`CageError::ValueOutOfRange`] with [`Parameter::InnerRadius`] for a value that is not finite, is negative beyond the
/// linear resolution, or leaves the ring between the circles no wider than the linear resolution.
fn hole(inner: f64, radius: f64) -> Result<Option<f64>, CageError> {
    let out_of_range = CageError::ValueOutOfRange(Parameter::InnerRadius);
    if !inner.is_finite() {
        return Err(out_of_range);
    }
    match classify(inner, LINEAR_RESOLUTION) {
        Comparison::Within => Ok(None),
        Comparison::Less => Err(out_of_range),
        Comparison::Greater => match compare_with_tolerance(inner, radius, LINEAR_RESOLUTION) {
            Comparison::Less => Ok(Some(inner)),
            Comparison::Within | Comparison::Greater => Err(out_of_range),
        },
    }
}
