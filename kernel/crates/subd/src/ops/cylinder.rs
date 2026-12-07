//! Cylinder: a tube of quads, its ends open or capped.

use pm_geometry::Frame;

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::ops::round::{Blueprint, Caps, Row, add_capped_tube, effective_caps, faces_around, rings};
use crate::ops::{Outcome, count, size};
use crate::source::GeometrySource;

/// The parameters of the tool Cylinder.
///
/// The cylinder stands on the plane z = 0 of its frame with the centre of its base at the origin and rises `height` along
/// the z axis. Its tube has `faces[0]` faces around and `faces[1]` along; an end that is capped is closed by a disc of
/// quads (a grid in the middle and `cap_rings` rings around it) that shares the vertices of the end ring, whose edges are
/// creases: the surface has a sharp edge between tube and cap. An end that is not capped is a boundary. The faces face
/// outward.
///
/// The size holds for the surface: the limit points of the vertices of the tube lie on the circle of the radius at equal
/// heights (the cage radius of a ring is R · 6 / (4 + 2 cos(2π / m)) for m faces around), the limit points of the rim on
/// the rim circles, those of the caps in their planes. Between them the surface deviates from the cylinder by a fraction
/// of the radius that the tests measure.
///
/// # Examples
/// ```
/// use pm_geometry::Frame;
/// use pm_subd::{Caps, Cage, CageOp, CylinderParameters, NoGeometry};
///
/// let op = CageOp::Cylinder(CylinderParameters {
///     frame: Frame::WORLD,
///     radius: 10.0,
///     height: 25.0,
///     faces: [8, 2],
///     caps: Caps { bottom: true, top: true },
///     cap_rings: 1,
/// });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a cylinder").cage;
/// // The tube of 8 × 2 faces and, at each end, a grid of 2 × 2 faces with a ring of 8 faces around it.
/// assert_eq!(cage.face_count(), 16 + 2 * (4 + 8));
/// assert!(cage.signed_volume() > 0.0);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderParameters {
    /// The frame: the axis (z) and the centre of the base.
    pub frame: Frame,
    /// The radius, in millimetres; above the linear resolution.
    pub radius: f64,
    /// The height, in millimetres; above the linear resolution.
    pub height: f64,
    /// The number of faces around the axis ([`FACES_AROUND_MIN`](crate::FACES_AROUND_MIN) to
    /// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX), and even if an end is capped) and along it (1 to
    /// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX)).
    pub faces: [u32; 2],
    /// The ends that are closed.
    pub caps: Caps,
    /// The number of rings of quads of a cap, 1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX); not read
    /// where no end is capped.
    pub cap_rings: u32,
}

/// Runs the tool Cylinder: adds the cylinder to the cage as a component of its own. The faces are selected.
///
/// The faces are numbered with the tube first, ring by ring from the base up, then the cap at the base, then the cap at
/// the top, each as a disc ([`DiscParameters`](crate::DiscParameters)).
///
/// # Parameters
/// - `cage`: the cage the cylinder is added to.
/// - `parameters`: the frame, the size, the counts and the caps.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::SizeNotPositive`] for a radius or a height that is not a finite number above the linear resolution;
/// [`CageError::CountOutOfRange`] for a count outside its range or odd faces around with a cap;
/// [`CageError::PositionOutsideModel`] if the cylinder leaves the model space.
///
/// # Cost
/// The layout of the shape and one least-squares solve of the positions: O(faces) per round of the method of conjugate
/// gradients, about a hundred rounds at most at the counts of the tests.
pub(crate) fn run(
    cage: &Cage,
    parameters: &CylinderParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let radius = size(parameters.radius, Parameter::Radius)?;
    let height = size(parameters.height, Parameter::Height)?;
    let along = count(parameters.faces[1], Parameter::FacesAlong)?;
    let rows: Vec<Row> = (0..=along)
        .map(|j| Row {
            radius,
            z: height * (j as f64 / along as f64),
        })
        .collect();
    let capped = effective_caps(&rows, parameters.caps);
    let any_cap = capped.bottom || capped.top;
    let around = faces_around(parameters.faces[0], any_cap)?;
    let cap_rings = if any_cap { rings(parameters.cap_rings)? } else { 1 };
    let mut blueprint = Blueprint::new();
    add_capped_tube(&mut blueprint, &rows, around, parameters.caps, cap_rings);
    blueprint.place(cage, &parameters.frame)
}
