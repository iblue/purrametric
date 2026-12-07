//! Straighten: vertices are projected onto a line.

use pm_geometry::Line;
use pm_numerics::{Scatter, Vec3};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::ops::support::{distinct, moved, require_vertices};
use crate::source::GeometrySource;

/// The parameters of the tool Straighten: the selected vertices are projected onto a line.
///
/// # Under symmetry
///
/// Moves only ([`SymmetryClass::MovesOnly`](crate::SymmetryClass::MovesOnly)): on a cage with a symmetric component it
/// runs on the domain alone, whatever image of its elements is named. A vertex on a bounding plane keeps its place on
/// it, the two copies of a vertex on the half-planes of a radial symmetry move together, and the images follow from the
/// fold.
#[derive(Clone, Debug, PartialEq)]
pub struct StraightenParameters {
    /// The vertices to straighten; repeats count once. At least one.
    pub vertices: Vec<CageVertexId>,
    /// The line to project onto, or the best-fit line of the vertices: the line through their centroid along the
    /// direction in which they spread most ([`Scatter::line_direction`]).
    pub line: Option<Line>,
}

/// Runs the tool Straighten. The vertices are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the vertices and the line.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the vertices.
///
/// # Errors
/// [`CageError::TooFewElements`] for no vertex; [`CageError::DegenerateFit`] for the best fit of vertices that coincide or
/// spread equally in two directions, which have no best-fit line. A frozen vertex gets its position back from
/// [`Cage::apply`](crate::Cage::apply).
///
/// # Cost
/// O(selected vertices).
pub(crate) fn run(
    cage: &Cage,
    parameters: &StraightenParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_vertices(cage, &parameters.vertices);
    let vertices = distinct(&parameters.vertices);
    if vertices.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let (origin, direction): (Vec3, Vec3) = match &parameters.line {
        Some(line) => (line.origin(), line.direction()),
        None => {
            let scatter = Scatter::of(vertices.iter().map(|&v| (cage.vertex(v).position(), 1.0)));
            let direction = scatter.line_direction().ok_or(CageError::DegenerateFit)?;
            (scatter.centre, direction)
        }
    };
    let mut builder = CageBuilder::new(cage);
    for &vertex in &vertices {
        let position = cage.vertex(vertex).position();
        builder.set_position(vertex, origin + direction * (position - origin).dot(direction));
    }
    moved(
        builder.finish().cage,
        Elements::default(),
        Elements {
            vertices,
            ..Elements::default()
        },
    )
}
