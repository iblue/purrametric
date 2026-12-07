//! Set Position: chosen coordinates of vertices are set to a value or to their mean.

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::ops::support::{distinct, moved, require_vertices, unchanged};
use crate::source::GeometrySource;

/// What a coordinate is set to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Coordinate {
    /// The value, in millimetres.
    Value(f64),
    /// The mean of the coordinate over the selected vertices, before the tool.
    Mean,
}

/// The parameters of the tool Set Position: chosen coordinates of the selected vertices, in the axes of the world, are
/// set to a value or to their mean. The coordinates that are not chosen stay.
///
/// # Under symmetry
///
/// Moves only ([`SymmetryClass::MovesOnly`](crate::SymmetryClass::MovesOnly)): on a cage with a symmetric component it
/// runs on the domain alone, whatever image of its elements is named. A vertex on a bounding plane keeps its place on
/// it, the two copies of a vertex on the half-planes of a radial symmetry move together, and the images follow from the
/// fold.
#[derive(Clone, Debug, PartialEq)]
pub struct SetPositionParameters {
    /// The vertices; repeats count once. At least one.
    pub vertices: Vec<CageVertexId>,
    /// For the x, y and z coordinate what it is set to, or nothing to leave it.
    pub coordinates: [Option<Coordinate>; 3],
}

/// Runs the tool Set Position. The vertices are selected. If no coordinate is chosen, nothing changes and the cage is
/// returned as it is.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the vertices and the coordinates.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the vertices.
///
/// # Errors
/// [`CageError::TooFewElements`] for no vertex; [`CageError::ValueOutOfRange`] with [`Parameter::Coordinate`] for a value
/// that is not finite; [`CageError::PositionOutsideModel`] for a value outside the model space. A frozen vertex gets its
/// position back from [`Cage::apply`](crate::Cage::apply).
///
/// # Cost
/// O(selected vertices).
pub(crate) fn run(
    cage: &Cage,
    parameters: &SetPositionParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_vertices(cage, &parameters.vertices);
    let vertices = distinct(&parameters.vertices);
    if vertices.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    for coordinate in parameters.coordinates.iter().flatten() {
        if let Coordinate::Value(value) = coordinate
            && !value.is_finite()
        {
            return Err(CageError::ValueOutOfRange(Parameter::Coordinate));
        }
    }
    if parameters.coordinates.iter().all(Option::is_none) {
        return Ok(unchanged(cage));
    }
    let centre = Vec3::centroid(vertices.iter().map(|&v| cage.vertex(v).position()));
    let mut builder = CageBuilder::new(cage);
    for &vertex in &vertices {
        let mut position = cage.vertex(vertex).position();
        for (axis, coordinate) in parameters.coordinates.iter().enumerate() {
            let value = match coordinate {
                None => continue,
                Some(Coordinate::Value(value)) => *value,
                Some(Coordinate::Mean) => centre.component(axis),
            };
            let mut components: [f64; 3] = position.into();
            components[axis] = value;
            position = Vec3::from(components);
        }
        builder.set_position(vertex, position);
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
