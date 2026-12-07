//! Cone: a cone or a truncated cone, its ends open or capped.

use pm_geometry::Frame;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, classify};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::ops::round::{
    Blueprint, Caps, Row, TIP_FACES_MAX, add_capped_tube, count_between, effective_caps, faces_around, rings,
};
use crate::ops::{Outcome, count, size};
use crate::source::GeometrySource;

/// The parameters of the tool Cone.
///
/// The cone stands on the plane z = 0 of its frame with the centre of its base at the origin and rises `height` along the
/// z axis, from the circle of the first radius to the circle of the second. Where a radius is 0 that end is a tip: one
/// vertex, tagged as a corner, with a fan of triangles around it. Its tube has `faces[0]` faces around and `faces[1]`
/// along; an end that is capped is closed by a disc of quads that shares the vertices of the end ring, whose edges are
/// creases. A cap on the end of a tip is not made: the tip closes it. The faces face outward.
///
/// The size holds for the surface as for [`CylinderParameters`](crate::CylinderParameters): the limit points of the
/// vertices lie on the cone, a tip is its own limit point. Around a tip the surface is the frames of the cells of its
/// fan, which are G0 across their spokes.
///
/// # Examples
/// ```
/// use pm_geometry::Frame;
/// use pm_subd::{Caps, Cage, CageOp, ConeParameters, NoGeometry};
///
/// let op = CageOp::Cone(ConeParameters {
///     frame: Frame::WORLD,
///     radii: [10.0, 0.0],
///     height: 25.0,
///     faces: [8, 2],
///     caps: Caps { bottom: true, top: false },
///     cap_rings: 1,
/// });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a cone").cage;
/// // A fan of 8 triangles at the tip, a ring of 8 quads below it, and the cap at the base.
/// assert_eq!(cage.face_count(), 8 + 8 + (4 + 8));
/// assert_eq!(cage.vertices().filter(|(_, vertex)| vertex.is_corner()).count(), 1);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConeParameters {
    /// The frame: the axis (z) and the centre of the base.
    pub frame: Frame,
    /// The radius at the base and the radius at the height, in millimetres; each 0 or above the linear resolution, not
    /// both 0.
    pub radii: [f64; 2],
    /// The height, in millimetres; above the linear resolution.
    pub height: f64,
    /// The number of faces around the axis ([`FACES_AROUND_MIN`](crate::FACES_AROUND_MIN) to
    /// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX), even if an end is capped, and at most
    /// [`TIP_FACES_MAX`] if an end is a tip) and along it (1 to
    /// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX)).
    pub faces: [u32; 2],
    /// The ends that are closed.
    pub caps: Caps,
    /// The number of rings of quads of a cap, 1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX); not read
    /// where no end is capped.
    pub cap_rings: u32,
}

/// A radius of a cone: 0 for a tip, else a length above the linear resolution.
///
/// # Errors
/// [`CageError::SizeNotPositive`] with [`Parameter::Radius`] for a radius that is not finite or is negative beyond the
/// linear resolution.
fn radius(value: f64) -> Result<f64, CageError> {
    if !value.is_finite() {
        return Err(CageError::SizeNotPositive(Parameter::Radius));
    }
    match classify(value, LINEAR_RESOLUTION) {
        Comparison::Within => Ok(0.0),
        Comparison::Greater => Ok(value),
        Comparison::Less => Err(CageError::SizeNotPositive(Parameter::Radius)),
    }
}

/// Runs the tool Cone: adds the cone to the cage as a component of its own. The faces are selected.
///
/// The faces are numbered as those of [`CylinderParameters`](crate::CylinderParameters): the tube from the base up (a fan
/// of triangles at a tip), then the caps.
///
/// # Parameters
/// - `cage`: the cage the cone is added to.
/// - `parameters`: the frame, the size, the counts and the caps.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::SizeNotPositive`] for a radius that is not 0 or a finite number above the linear resolution, for both
/// radii 0, and for a height that is not a finite number above the linear resolution; [`CageError::CountOutOfRange`] for a
/// count outside its range, odd faces around with a cap, or more than [`TIP_FACES_MAX`] faces around a tip;
/// [`CageError::PositionOutsideModel`] if the cone leaves the model space.
///
/// # Cost
/// The layout of the shape and one least-squares solve of the positions: O(faces) per round of the method of conjugate
/// gradients, about a hundred rounds at most at the counts of the tests.
pub(crate) fn run(
    cage: &Cage,
    parameters: &ConeParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let radii = [radius(parameters.radii[0])?, radius(parameters.radii[1])?];
    let height = size(parameters.height, Parameter::Height)?;
    let along = count(parameters.faces[1], Parameter::FacesAlong)?;
    let rows: Vec<Row> = (0..=along)
        .map(|j| {
            let t = j as f64 / along as f64;
            Row {
                // The ends are the given radii exactly, so that a tip is exactly 0.
                radius: match j {
                    0 => radii[0],
                    _ if j == along => radii[1],
                    _ => radii[0] + (radii[1] - radii[0]) * t,
                },
                z: height * t,
            }
        })
        .collect();
    let tips = [radii[0], radii[1]].map(|r| classify(r, LINEAR_RESOLUTION) == Comparison::Within);
    if tips[0] && tips[1] {
        return Err(CageError::SizeNotPositive(Parameter::Radius));
    }
    let capped = effective_caps(&rows, parameters.caps);
    let any_cap = capped.bottom || capped.top;
    let around = faces_around(parameters.faces[0], any_cap)?;
    if tips[0] || tips[1] {
        count_between(parameters.faces[0], Parameter::FacesAround, 0, TIP_FACES_MAX)?;
    }
    let cap_rings = if any_cap { rings(parameters.cap_rings)? } else { 1 };
    let mut blueprint = Blueprint::new();
    add_capped_tube(&mut blueprint, &rows, around, parameters.caps, cap_rings);
    blueprint.place(cage, &parameters.frame)
}
