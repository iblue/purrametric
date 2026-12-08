//! Extrude Curves: a strip of quads along chains of curves moved by a vector.

use pm_geometry::{CurveChain, Frame};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::fit::{Strand, fit_chain};
use crate::ops::lattice::{LatticeSpec, add_lattice};
use crate::ops::round::Blueprint;
use crate::ops::{Outcome, count, direction, finite};
use crate::source::GeometrySource;

/// The parameters of the tool Extrude Curves: each chain of curves is fitted ([`fit_chain`](crate::fit_chain)) and copied
/// along the direction in equal steps, and the rows between the copies are quads.
///
/// Each chain becomes a strip of its own, a component with `faces[0]` faces along the chain and `faces[1]` along the
/// direction. The first row is the fitted chain and the last its copy moved by `distance` along `direction`, in
/// `faces[1]` equal steps; a kink of a chain is a vertex whose edges along the direction are creased, so the surface has a
/// sharp edge there. The faces face along the direction of the chain crossed with the direction of the extrusion, so a
/// chain that runs counter-clockwise about the direction (seen against it) gives a tube whose faces point outward for a
/// positive distance.
///
/// What holds exactly: the boundary curves of the strip at both ends pass through the samples of the chain and its copy
/// (the limit point of every vertex of the first row is its sample on the curve, and of the last row the sample moved),
/// and the rows between lie at equal fractions of the distance. Between the samples the surface is the cubic spline
/// through them.
/// This holds where no face of that cage turns over; where one would, the limit points are the nearest to the samples
/// under the linear constraints that keep every face facing its nominal side, the rule by which every created shape is
/// placed, and they leave the samples near those faces.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::{Cage, CageOp, ExtrudeCurvesParameters, NoGeometry};
///
/// // A straight chain of length 4 along x, extruded 2 along z: a plane of 4 × 2 faces.
/// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
/// let chain = CurveChain::new(vec![ChainPiece::new(line, 0.0, 4.0, false)], false);
/// let op = CageOp::ExtrudeCurves(ExtrudeCurvesParameters {
///     curves: vec![chain],
///     direction: Vec3::Z,
///     distance: 2.0,
///     faces: [4, 2],
/// });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a strip").cage;
/// assert_eq!((cage.vertex_count(), cage.face_count()), (5 * 3, 4 * 2));
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct ExtrudeCurvesParameters {
    /// The chains of curves, each in its direction of travel; at least one.
    pub curves: Vec<CurveChain>,
    /// The direction of the extrusion; not zero.
    pub direction: Vec3,
    /// The distance along the direction, in millimetres; negative to extrude against it; its size above the linear
    /// resolution.
    pub distance: f64,
    /// The number of faces along each chain ([`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX) at most; at least
    /// 3 for a closed chain and at least the number of its runs between kinks) and along the direction (1 to
    /// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX)).
    pub faces: [u32; 2],
}

/// Runs the tool Extrude Curves: adds a strip per chain to the cage as a component of its own. The faces are selected.
///
/// The faces of a chain are numbered row by row along the direction, each row along the chain from its first vertex.
///
/// # Parameters
/// - `cage`: the cage the strips are added to.
/// - `parameters`: the chains, the direction, the distance and the counts.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::EmptySelection`] for no chain; [`CageError::NotFinite`] or [`CageError::ZeroDirection`] for a direction
/// that is no direction; [`CageError::SizeNotPositive`] with [`Parameter::Extent`] for a distance that is not a finite
/// number of more than the linear resolution in size; [`CageError::CountOutOfRange`] for a count out of range (with
/// [`Parameter::Profiles`] for the faces along a chain); the errors of [`fit_chain`](crate::fit_chain);
/// [`CageError::ShapeOutsideModel`] or [`CageError::PositionOutsideModel`] if a strip leaves the model space.
///
/// # Cost
/// The fit of every chain, the layout of the strips and one least-squares solve of the positions, which starts at the
/// exact positions and does no round for a strip without a pole.
pub(crate) fn run(
    cage: &Cage,
    parameters: &ExtrudeCurvesParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    if parameters.curves.is_empty() {
        return Err(CageError::EmptySelection);
    }
    let direction = direction(parameters.direction, Parameter::Direction)?;
    let distance = finite(parameters.distance, Parameter::Extent)?;
    if classify(distance, LINEAR_RESOLUTION) == Comparison::Within {
        return Err(CageError::SizeNotPositive(Parameter::Extent));
    }
    let along = count(parameters.faces[1], Parameter::FacesAlong)?;
    let offset = direction * distance;
    let mut blueprint = Blueprint::new();
    for chain in &parameters.curves {
        let fitted = fit_chain(chain, parameters.faces[0], Parameter::Profiles)?;
        let samples: Vec<Vec<Vec3>> = (0..=along)
            .map(|row| {
                let shift = offset * (row as f64 / along as f64);
                fitted.samples.iter().map(|sample| sample.point + shift).collect()
            })
            .collect();
        let rows = Strand::new(along + 1, false, Vec::new());
        add_lattice(
            &mut blueprint,
            &LatticeSpec {
                samples: &samples,
                rows: &rows,
                columns: &fitted.strand,
                poles: &[],
                reversed: false,
            },
        );
    }
    blueprint.place(cage, &Frame::WORLD)
}

#[cfg(test)]
#[path = "extrude_curves_tests.rs"]
mod tests;
