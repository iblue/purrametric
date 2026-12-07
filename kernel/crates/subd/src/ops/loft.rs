//! Loft: a surface through sections, with the rows between them on the cubic spline through corresponding points.

use std::sync::Arc;

use pm_geometric_algorithms::PreparedCurve;
use pm_geometry::{CubicEnds, CurveChain, Frame, NurbsCurve, centripetal_nodes};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_with_tolerance};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::fit::{FittedChain, Strand, fit_chain, fit_chain_as, is_cyclic, run_count};
use crate::ops::lattice::{LatticeSpec, add_lattice};
use crate::ops::round::{Blueprint, FACES_AROUND_MIN};
use crate::ops::{Outcome, count};
use crate::source::GeometrySource;

/// The parameters of the tool Loft: sections (chains of curves) fitted with the same division, and rows between them.
///
/// Each section is fitted ([`fit_chain`](crate::fit_chain)) with `faces[0]` faces; the first as given, the others with
/// the same number of faces in every run between kinks ([`fit_chain_as`](crate::fit_chain_as)), so that the vertices of
/// the sections correspond one by one and the kinks correspond. The vertex 0 of the first section is the first point of
/// its chain as given (the first kink if it is closed and has kinks); of a later section, if it is closed and has no kink,
/// the point nearest to the vertex 0 of the section before it; if it is open, or closed with kinks, its first point as
/// given (its first kink). The sections must run the same way round.
///
/// The rows are the sections and `faces[1]` rows between each two: for every vertex of the sections, the cubic spline
/// through its points in all sections (twice differentiable, centripetal nodes from the points themselves,
/// [`centripetal_nodes`](pm_geometry::centripetal_nodes); natural ends, or periodic for a closed loft) is taken at equal
/// fractions of the parameter between the sections. A closed loft passes from the last section back to the first with
/// `faces[1]` rows between them as well. The faces face along the direction of the sections crossed with the direction
/// from one section to the next; a closed result faces outward.
///
/// What holds exactly: the limit point of every vertex of the sections is its sample on the section, so the surface passes
/// through the sections at their samples, and every vertex of a row between sections has its limit point on the spline of
/// its column. Between the samples the surface is the cubic spline through them.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::{Cage, CageOp, LoftParameters, NoGeometry};
///
/// // Two parallel sections of length 4, one at z = 0 and one at z = 3: a plane of 4 × 2 faces.
/// let section = |z: f64| {
///     let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X));
///     CurveChain::new(vec![ChainPiece::new(line, 0.0, 4.0, false)], false)
/// };
/// let op = CageOp::Loft(LoftParameters { sections: vec![section(0.0), section(3.0)], faces: [4, 2], closed: false });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a loft").cage;
/// assert_eq!((cage.vertex_count(), cage.face_count()), (5 * 3, 4 * 2));
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct LoftParameters {
    /// The sections in order, each a chain of curves in its direction of travel; at least 2, at least 3 if the loft is
    /// closed. All closed or all open, with the same number of runs between kinks.
    pub sections: Vec<CurveChain>,
    /// The number of faces along each section (as for [`ExtrudeCurvesParameters`](crate::ExtrudeCurvesParameters)) and
    /// between each two sections (1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX); for a closed loft the
    /// rows around add up to at least [`FACES_AROUND_MIN`]).
    pub faces: [u32; 2],
    /// Whether the loft returns from the last section to the first.
    pub closed: bool,
}

/// The closed chain `chain` begun at its point nearest to `near`.
///
/// # Preconditions
/// The chain is closed.
fn restarted_near(chain: &CurveChain, near: Vec3) -> CurveChain {
    let mut best: Option<(usize, f64, f64)> = None;
    for (piece, p) in chain.pieces().iter().enumerate() {
        let (parameter, distance) = PreparedCurve::new(&p.curve, p.t0, p.t1).project(near);
        // The first of two pieces equally near is kept: only a strictly nearer one replaces it.
        let nearer =
            best.is_none_or(|(_, _, d)| compare_with_tolerance(distance, d, LINEAR_RESOLUTION) == Comparison::Less);
        if nearer {
            best = Some((piece, parameter, distance));
        }
    }
    let (piece, parameter, _) = best.expect("a chain has a piece");
    let (open, _) = chain.opened(Some((piece, parameter)));
    CurveChain::new(open.pieces().to_vec(), true)
}

/// The sections fitted with the same division and the same start, in order.
///
/// # Errors
/// [`CageError::SectionMismatch`] with the position of the first section that is open where the first is closed, has
/// another number of runs, or another structure of kinks than the first; the errors of [`fit_chain`](crate::fit_chain).
fn fitted_sections(sections: &[CurveChain], faces: u32) -> Result<Vec<FittedChain>, CageError> {
    let first = fit_chain(&sections[0], faces, Parameter::Sections)?;
    let mut fitted = vec![first];
    for (k, section) in sections.iter().enumerate().skip(1) {
        let reference = &fitted[0];
        if section.is_closed() != reference.strand.is_closed() || run_count(section) != reference.run_faces.len() {
            return Err(CageError::SectionMismatch(k));
        }
        let previous = fitted[k - 1].samples[0].point;
        let chain = if section.is_closed() && is_cyclic(section) {
            restarted_near(section, previous)
        } else {
            section.clone()
        };
        let next = fit_chain_as(&chain, &reference.run_faces, Parameter::Sections)?;
        if next.strand != reference.strand {
            return Err(CageError::SectionMismatch(k));
        }
        fitted.push(next);
    }
    Ok(fitted)
}

/// Runs the tool Loft: adds the surface to the cage as a component of its own. The faces are selected.
///
/// The faces are numbered row by row from the first section, each row along the sections from the vertex 0.
///
/// # Parameters
/// - `cage`: the cage the surface is added to.
/// - `parameters`: the sections, the counts and whether the loft is closed.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::TooFewElements`] for fewer than two sections, or fewer than three in a closed loft;
/// [`CageError::SectionMismatch`] for a section that does not correspond to the first;
/// [`CageError::CountOutOfRange`] with [`Parameter::FacesBetween`] for a count between the sections out of range or a
/// closed loft with fewer than [`FACES_AROUND_MIN`] rows, and the errors of [`fit_chain`](crate::fit_chain) with
/// [`Parameter::Sections`] for the count along them; [`CageError::SectionsTouch`] where the sections meet in a point of a
/// column; [`CageError::ZeroVolume`] for a closed result without volume; [`CageError::ShapeOutsideModel`] or
/// [`CageError::PositionOutsideModel`] if the surface leaves the model space.
///
/// # Cost
/// The fit of every section, a spline per column, the layout of the shape and one least-squares solve of the positions,
/// which starts at the exact positions and does no round for a surface without a pole.
pub(crate) fn run(
    cage: &Cage,
    parameters: &LoftParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let sections = &parameters.sections;
    let needed = if parameters.closed { 3 } else { 2 };
    if sections.len() < needed {
        return Err(CageError::TooFewElements { needed });
    }
    let between = count(parameters.faces[1], Parameter::FacesBetween)?;
    let intervals = if parameters.closed {
        sections.len()
    } else {
        sections.len() - 1
    };
    let rows = if parameters.closed {
        sections.len() * between
    } else {
        intervals * between + 1
    };
    if parameters.closed && rows < FACES_AROUND_MIN as usize {
        return Err(CageError::CountOutOfRange(Parameter::FacesBetween));
    }
    let fitted = fitted_sections(sections, parameters.faces[0])?;
    let columns = fitted[0].samples.len();
    // The sections must not touch in a column: the spline through coinciding points has no parameter between them.
    for k in 0..intervals {
        let (a, b) = (&fitted[k], &fitted[(k + 1) % sections.len()]);
        if a.samples
            .iter()
            .zip(&b.samples)
            .any(|(p, q)| p.point.coincides(q.point, LINEAR_RESOLUTION))
        {
            return Err(CageError::SectionsTouch(k));
        }
    }
    let mut table = vec![vec![Vec3::ZERO; columns]; rows];
    for column in 0..columns {
        let points: Vec<Vec3> = fitted.iter().map(|f| f.samples[column].point).collect();
        let nodes = if parameters.closed {
            centripetal_nodes(&[points.as_slice(), &points[..1]].concat())
        } else {
            centripetal_nodes(&points)
        };
        let ends = if parameters.closed {
            CubicEnds::Closed
        } else {
            CubicEnds::Open([None, None])
        };
        let spline = NurbsCurve::interpolating(&nodes, &points, ends).map_err(|_| CageError::SectionsTouch(0))?;
        let spline = Arc::new(spline);
        for (row, line) in table.iter_mut().enumerate() {
            let (section, step) = (row / between, row % between);
            // A section is its own sample; between two the spline is taken at equal fractions of the nodes.
            line[column] = if step == 0 {
                points[section % sections.len()]
            } else {
                let fraction = step as f64 / between as f64;
                spline.eval(nodes[section] + (nodes[section + 1] - nodes[section]) * fraction)
            };
        }
    }
    let rows_strand = Strand::new(rows, parameters.closed, Vec::new());
    let mut blueprint = Blueprint::new();
    add_lattice(
        &mut blueprint,
        &LatticeSpec {
            samples: &table,
            rows: &rows_strand,
            columns: &fitted[0].strand,
            poles: &[],
            reversed: false,
        },
    );
    blueprint.face_outward()?;
    blueprint.place(cage, &Frame::WORLD)
}

#[cfg(test)]
#[path = "loft_tests.rs"]
mod tests;
