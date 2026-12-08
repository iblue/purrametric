//! Pipe: a tube of quads around a path, in a frame that does not turn about it, its ends open, flat or round.

use std::f64::consts::{FRAC_PI_2, TAU};

use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify, cos, sin, sqrt};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::fit::fit_chain;
use crate::ops::round::{Blueprint, DiscShape, Facing, add_disc, centre_phase, faces_around, rings};
use crate::ops::sweep::{add_swept, carry_along};
use crate::ops::{Outcome, size};
use crate::source::GeometrySource;

/// How an end of a pipe is closed.
///
/// # Examples
/// ```
/// use pm_subd::PipeEnd;
///
/// // A pipe with a flat end at its start and a round one at its end.
/// let ends = [PipeEnd::Flat, PipeEnd::Round];
/// assert_ne!(ends[0], ends[1]);
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PipeEnd {
    /// Left open: the ring of the end is a boundary.
    Open,
    /// Closed by a disc of quads (a grid in the middle and rings around it), joined to the tube along a rim of creases.
    Flat,
    /// Closed by a hemisphere of quads: the disc of quads lifted onto the half sphere by the polar angle, joined to the
    /// tube without a crease.
    Round,
}

/// The parameters of the tool Pipe: a ring of the radius around the fitted path at each of its points.
///
/// The rings are the circle of the radius across the start of the path, carried along it like the profile of a Sweep
/// ([`SweepParameters`](crate::SweepParameters)): in the frame that does not turn about the path. The tube has `faces[0]`
/// faces around and `faces[1]` along the path, a kink of the path is a ring whose edges are creased. A closed path closes
/// the tube and its ends are not read. A closed pipe (the ends closed, or a closed path) faces outward; the faces of an
/// open one face outward as well.
///
/// What holds exactly: the limit point of every vertex of a ring lies on the circle of the radius about the path point of
/// its row, across the path, so the limit points of each ring lie at the radius from the path; the rim of a cap lies on
/// the last ring, a flat cap in the plane of the ring, and the limit points of a round cap on the sphere of the radius about
/// the path point of the end. Between the limit points the surface is the cubic spline through them. The one exception is
/// a round end whose cage would have faces turned over, where the bands of the tube are more than about 3.5 times as long
/// as the arc of the ring of the end next to the rim (a tube of few bands and many faces around): the limit points of the
/// vertices near the rim then give way, by up to about a millimetre at a radius of 10, so that no face turns over (the
/// rule of the faces of a round end).
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::{Cage, CageOp, NoGeometry, PipeEnd, PipeParameters};
///
/// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
/// let op = CageOp::Pipe(PipeParameters {
///     path: CurveChain::new(vec![ChainPiece::new(line, 0.0, 10.0, false)], false),
///     radius: 2.0,
///     faces: [8, 5],
///     ends: [PipeEnd::Open, PipeEnd::Open],
///     cap_rings: 1,
/// });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a pipe").cage;
/// // Six rings of 8 vertices and five bands of 8 faces.
/// assert_eq!((cage.vertex_count(), cage.face_count()), (6 * 8, 5 * 8));
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct PipeParameters {
    /// The path, a chain of curves in its direction of travel.
    pub path: CurveChain,
    /// The radius of the tube, in millimetres; above the linear resolution.
    pub radius: f64,
    /// The number of faces around the path (3 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX)) and along it (as for [`SweepParameters`](crate::SweepParameters)).
    pub faces: [u32; 2],
    /// How the start and the end of the path are closed; not read for a closed path.
    pub ends: [PipeEnd; 2],
    /// The number of rings of quads of a cap, 1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX); not read
    /// where no end is closed.
    pub cap_rings: u32,
}

/// Runs the tool Pipe: adds the tube to the cage as a component of its own. The faces are selected.
///
/// The faces are numbered with the tube first, ring by ring from the start of the path, each ring around from its first
/// vertex, then the cap at the start and the cap at the end, each as a disc ([`DiscParameters`](crate::DiscParameters)).
///
/// # Parameters
/// - `cage`: the cage the pipe is added to.
/// - `parameters`: the path, the radius, the counts and the ends.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::SizeNotPositive`] with [`Parameter::Radius`] for a radius that is not a finite number above the linear
/// resolution; [`CageError::CountOutOfRange`] for a count out of range (with [`Parameter::FacesAround`] around the path,
/// [`Parameter::Path`] along it); the errors of
/// [`fit_chain`](crate::fit_chain) for the path; [`CageError::PathUnsupported`] for a path that no frame carries along;
/// [`CageError::ShapeOutsideModel`] or [`CageError::PositionOutsideModel`] if the pipe leaves the model space.
///
/// # Cost
/// The fit of the path and of the ring, a carriage per row, the layout of the shape and one least-squares solve of the
/// positions; for a round end whose faces would turn over, the convex program of the faces in addition (up to about 100
/// to 250 ms per end at 64 faces around and one band, a few milliseconds at 16 faces around).
pub(crate) fn run(
    cage: &Cage,
    parameters: &PipeParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let radius = size(parameters.radius, Parameter::Radius)?;
    let closed = parameters.path.is_closed();
    let ends = if closed { [PipeEnd::Open; 2] } else { parameters.ends };
    let capped = ends.iter().any(|&end| end != PipeEnd::Open);
    let around = faces_around(parameters.faces[0])?;
    let cap_rings = if capped { rings(parameters.cap_rings)? } else { 1 };
    let carried = carry_along(&parameters.path, parameters.faces[1], None, true)?;
    // The ring across the start of the path, in the frame whose z axis is the tangent there, from the angle of the first
    // vertex of a disc that fits it (so that a cap closes it) or from the x axis.
    let first = &carried.path.chain.pieces()[0];
    let (start, tangent) = (
        first.start(),
        first
            .tangent_at(first.start_parameter())
            .normalized()
            .ok_or(CageError::PathUnsupported(Parameter::Path))?,
    );
    let frame = Frame::new(start, tangent, tangent.any_perpendicular()).expect("a perpendicular is across the tangent");
    let phase = if capped { centre_phase(around) } else { 0.0 };
    let from = TAU * phase / around as f64;
    let ring = CurveChain::new(
        vec![ChainPiece::new(
            Curve::Circle(Circle::new(frame, radius)),
            from,
            from + TAU,
            false,
        )],
        true,
    );
    let fitted = fit_chain(&ring, parameters.faces[0], Parameter::FacesAround)?;
    let mut blueprint = Blueprint::new();
    let lattice = add_swept(&mut blueprint, &fitted, &carried);
    let last = lattice.vertices.len() - 1;
    for (end, row, facing, sign) in [(ends[0], 0, Facing::Down, -1.0), (ends[1], last, Facing::Up, 1.0)] {
        if end == PipeEnd::Open {
            continue;
        }
        let rim = &lattice.vertices[row];
        let motion = carried.rows[row];
        let shape = DiscShape {
            radius,
            hole: None,
            rings: cap_rings,
            z: 0.0,
            facing,
            around,
            phase,
        };
        let place = |local: Vec3| motion.apply_point(frame.global(local));
        match end {
            PipeEnd::Flat => {
                add_disc(&mut blueprint, &shape, Some(rim), &place);
                for k in 0..around {
                    blueprint.crease(rim[k], rim[(k + 1) % around]);
                }
            }
            PipeEnd::Round => {
                add_disc(&mut blueprint, &shape, Some(rim), &|local| {
                    place(onto_hemisphere(local, radius, sign))
                });
            }
            PipeEnd::Open => {}
        }
    }
    blueprint.face_outward()?;
    blueprint.place(cage, &Frame::WORLD)
}

/// The point of the hemisphere of radius `radius` about the origin, on the side `sign` of the plane z = 0, that a point of
/// the disc in that plane goes to: the same direction from the axis, at the polar angle that is the fraction ρ / `radius`
/// of a right angle for the distance ρ from the axis.
///
/// The centre of the disc is the pole, the rim (ρ = `radius`) the equator.
///
/// # Parameters
/// - `local`: the point of the disc, at most `radius` from the origin in the plane z = 0.
/// - `radius`: the radius of the disc and the hemisphere.
/// - `sign`: 1 for the hemisphere above the plane, −1 for the one below.
fn onto_hemisphere(local: Vec3, radius: f64, sign: f64) -> Vec3 {
    let rho = sqrt(local.x * local.x + local.y * local.y);
    if classify(rho, LINEAR_RESOLUTION) == Comparison::Within {
        return Vec3::new(0.0, 0.0, sign * radius);
    }
    let polar = FRAC_PI_2 * rho / radius;
    Vec3::new(
        local.x / rho * radius * sin(polar),
        local.y / rho * radius * sin(polar),
        sign * radius * cos(polar),
    )
}

#[cfg(test)]
#[path = "pipe_tests.rs"]
mod tests;
