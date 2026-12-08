//! Revolve: chains of curves turned about an axis, in equal steps.

use std::f64::consts::TAU;

use pm_geometry::{CurveChain, Frame, Line};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify, compare_with_tolerance,
};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::fit::{FittedChain, Strand, fit_chain};
use crate::ops::lattice::{LatticeSpec, PoleKind, add_lattice};
use crate::ops::round::{Blueprint, POLE_FACES_MAX, TIP_FACES_MAX};
use crate::ops::{Outcome, count, finite};
use crate::source::GeometrySource;

/// The parameters of the tool Revolve: each chain of curves is fitted ([`fit_chain`](crate::fit_chain)) and turned about an
/// axis in equal steps; the rings between the copies are quads.
///
/// Each chain becomes a component of its own with `faces[0]` faces along the chain and `faces[1]` around the axis. The
/// angle is counted counter-clockwise looking against the direction of the axis; a negative angle turns the other way.
/// A full turn (its size 2π within the angular resolution) closes the rings: the result has no boundary along them and
/// `faces[1]` distinct rings, at least 3; a partial turn has `faces[1] + 1` rings and two boundary chains, the chain and
/// its last copy. A closed result faces outward; otherwise the faces face along the direction of the chain crossed with
/// the direction of the turn.
///
/// A point of the chain on the axis (within the linear resolution), at an end of the chain, is one vertex whose faces are
/// a fan of triangles: a smooth vertex if the chain leaves the axis at a right angle (a pole of a sphere), a corner
/// otherwise (the tip of a cone). A chain that touches the axis anywhere else, or whose radial direction turns over
/// between two samples (a profile that crosses the axis), is refused.
///
/// What holds exactly: the limit point of every vertex is its sample on the chain turned by the angle of its ring, so the
/// rings lie on circles about the axis and the boundary curve of the surface along the chain passes through the samples
/// of the chain. Where the grid is a plain tensor product the cage points are those of the chain fitted and of the
/// radius rule of a ring of m vertices (R · 6 / (4 + 2 cos(2π / m))); at a pole they are solved so that the limit
/// points still lie on the samples. Between the limit points the surface is the cubic spline through them.
/// This holds where no face of that cage turns over; where one would, the limit points are the nearest to the samples
/// under the linear constraints that keep every face facing its nominal side, the rule by which every created shape is
/// placed, and they leave the samples near those faces.
///
/// # Examples
/// ```
/// use std::f64::consts::{FRAC_PI_2, PI};
/// use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::{Cage, CageOp, NoGeometry, RevolveParameters};
///
/// // A half circle of radius 5 from the north pole to the south pole, turned a full turn about the z axis: a sphere.
/// let frame = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::Z).expect("a frame");
/// let arc = ChainPiece::new(Curve::Circle(Circle::new(frame, 5.0)), 0.0, PI, false);
/// let op = CageOp::Revolve(RevolveParameters {
///     curves: vec![CurveChain::new(vec![arc], false)],
///     axis: Line::new(Vec3::ZERO, Vec3::Z),
///     angle: 2.0 * PI,
///     faces: [6, 8],
/// });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a sphere").cage;
/// // Two poles and five rings of 8 vertices; 8 triangles at each pole and 4 bands of 8 quads.
/// assert_eq!(cage.vertex_count(), 2 + 5 * 8);
/// assert_eq!(cage.face_count(), 2 * 8 + 4 * 8);
/// assert!(cage.signed_volume() > 0.0);
/// # let _ = FRAC_PI_2;
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct RevolveParameters {
    /// The chains of curves, each in its direction of travel; at least one.
    pub curves: Vec<CurveChain>,
    /// The axis: a point and a unit direction.
    pub axis: Line,
    /// The angle of the turn, in radians: nonzero, at most 2π in size.
    pub angle: f64,
    /// The number of faces along each chain (as for [`ExtrudeCurvesParameters`](crate::ExtrudeCurvesParameters)) and around
    /// the axis (1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX) for a partial turn, 3 to it for a full
    /// one; at most [`POLE_FACES_MAX`] where the chain has a pole).
    pub faces: [u32; 2],
}

/// The part of a point off the axis: its offset from the axis perpendicular to it.
fn radial(point: Vec3, axis: &Line) -> Vec3 {
    (point - axis.origin()).perpendicular_to(axis.direction())
}

/// Which samples of a fitted chain are poles, and of what kind.
///
/// # Errors
/// [`CageError::CrossesAxis`] if a sample off the ends lies on the axis, a closed chain has one on it, or the radial
/// direction of the chain turns over between two samples.
fn poles_of(fitted: &FittedChain, axis: &Line) -> Result<Vec<(usize, PoleKind)>, CageError> {
    let points: Vec<Vec3> = fitted.samples.iter().map(|s| s.point).collect();
    let on_axis: Vec<bool> = points
        .iter()
        .map(|&p| classify(radial(p, axis).length(), LINEAR_RESOLUTION) == Comparison::Within)
        .collect();
    let last = points.len() - 1;
    let closed = fitted.strand.is_closed();
    if on_axis
        .iter()
        .enumerate()
        .any(|(c, &on)| on && (closed || (c != 0 && c != last)))
    {
        return Err(CageError::CrossesAxis);
    }
    // The radial directions of two consecutive samples off the axis point into the same half plane, to within the
    // resolution over the nearer radius: a profile that crosses the axis turns them over.
    for pair in 0..points.len() - usize::from(!closed) {
        let (a, b) = (points[pair], points[(pair + 1) % points.len()]);
        let (ra, rb) = (radial(a, axis), radial(b, axis));
        let (Some(ua), Some(ub)) = (ra.normalized(), rb.normalized()) else {
            continue;
        };
        if on_axis[pair] || on_axis[(pair + 1) % points.len()] {
            continue;
        }
        let lever = if compare_with_tolerance(ra.length(), rb.length(), LINEAR_RESOLUTION) == Comparison::Less {
            ra.length()
        } else {
            rb.length()
        };
        if ua.side_within(ub, lever, LINEAR_RESOLUTION) == Comparison::Less {
            return Err(CageError::CrossesAxis);
        }
    }
    let chain_length = fitted
        .chain
        .length()
        .map_err(|_| CageError::CurveNotMeasurable(Parameter::Profiles))?;
    let piece_of_end = [(0, true), (last, false)];
    let mut poles = Vec::new();
    for (c, at_start) in piece_of_end {
        if !on_axis[c] {
            continue;
        }
        let pieces = fitted.chain.pieces();
        let (piece, parameter) = if at_start {
            (&pieces[0], pieces[0].start_parameter())
        } else {
            (&pieces[pieces.len() - 1], pieces[pieces.len() - 1].end_parameter())
        };
        let tangent = piece.tangent_at(parameter).normalized().ok_or(CageError::CrossesAxis)?;
        let kind = if tangent.is_perpendicular_within(axis.direction(), chain_length, LINEAR_RESOLUTION) {
            PoleKind::Smooth
        } else {
            PoleKind::Corner
        };
        poles.push((c, kind));
    }
    Ok(poles)
}

/// Runs the tool Revolve: adds a surface of revolution per chain to the cage as a component of its own. The faces are
/// selected.
///
/// The faces of a chain are numbered ring by ring around the axis, each ring along the chain from its first vertex.
///
/// # Parameters
/// - `cage`: the cage the surfaces are added to.
/// - `parameters`: the chains, the axis, the angle and the counts.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::EmptySelection`] for no chain; [`CageError::NotFinite`] with [`Parameter::Angle`] for an angle that is
/// not finite, [`CageError::ValueOutOfRange`] with [`Parameter::Angle`] for an angle of no extent or more than a full
/// turn; [`CageError::CountOutOfRange`] for a count out of range (with [`Parameter::FacesAround`] for the faces around
/// the axis, [`Parameter::Profiles`] along a chain); the errors of [`fit_chain`](crate::fit_chain);
/// [`CageError::CrossesAxis`] for a chain that crosses or touches the axis other than at an end;
/// [`CageError::ZeroVolume`] for a closed result without volume; [`CageError::ShapeOutsideModel`] or
/// [`CageError::PositionOutsideModel`] if the surface leaves the model space.
///
/// # Cost
/// The fit of every chain, the layout of the shape and one least-squares solve of the positions, which starts at the exact
/// positions and does no round for a surface without a pole.
pub(crate) fn run(
    cage: &Cage,
    parameters: &RevolveParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    if parameters.curves.is_empty() {
        return Err(CageError::EmptySelection);
    }
    let angle = finite(parameters.angle, Parameter::Angle)?;
    let full = compare_with_tolerance(angle.abs(), TAU, ANGULAR_RESOLUTION) == Comparison::Within;
    let beyond = compare_with_tolerance(angle.abs(), TAU, ANGULAR_RESOLUTION) == Comparison::Greater;
    if beyond || classify(angle, ANGULAR_RESOLUTION) == Comparison::Within {
        return Err(CageError::ValueOutOfRange(Parameter::Angle));
    }
    let around = count(parameters.faces[1], Parameter::FacesAround)?;
    if full && around < crate::FACES_AROUND_MIN as usize {
        return Err(CageError::CountOutOfRange(Parameter::FacesAround));
    }
    let sense = match classify(angle, ANGULAR_RESOLUTION) {
        Comparison::Less => -1.0,
        Comparison::Within | Comparison::Greater => 1.0,
    };
    let step = sense * if full { TAU } else { angle.abs() } / around as f64;
    let mut blueprint = Blueprint::new();
    for chain in &parameters.curves {
        let fitted = fit_chain(chain, parameters.faces[0], Parameter::Profiles)?;
        let poles = poles_of(&fitted, &parameters.axis)?;
        for &(_, kind) in &poles {
            let limit = match (full, kind) {
                (true, PoleKind::Smooth) => POLE_FACES_MAX,
                _ => TIP_FACES_MAX,
            };
            if around > limit as usize {
                return Err(CageError::CountOutOfRange(Parameter::FacesAround));
            }
        }
        let rows = if full { around } else { around + 1 };
        let samples: Vec<Vec<Vec3>> = (0..rows)
            .map(|row| {
                let turn = Transform::from_rotation_about(
                    parameters.axis.origin(),
                    parameters.axis.direction(),
                    step * row as f64,
                );
                fitted
                    .samples
                    .iter()
                    .enumerate()
                    .map(|(c, s)| {
                        if row == 0 || poles.iter().any(|&(p, _)| p == c) {
                            s.point
                        } else {
                            turn.apply_point(s.point)
                        }
                    })
                    .collect()
            })
            .collect();
        add_lattice(
            &mut blueprint,
            &LatticeSpec {
                samples: &samples,
                rows: &Strand::new(rows, full, Vec::new()),
                columns: &fitted.strand,
                poles: &poles,
                reversed: false,
            },
        );
    }
    blueprint.face_outward()?;
    blueprint.place(cage, &Frame::WORLD)
}

#[cfg(test)]
#[path = "revolve_tests.rs"]
mod tests;
