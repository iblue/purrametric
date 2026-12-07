//! Flatten: vertices are projected onto a plane.

use pm_geometry::Plane;
use pm_numerics::{Scatter, Vec3};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::ops::support::{distinct, moved, require_vertices};
use crate::source::GeometrySource;

/// The parameters of the tool Flatten: the selected vertices are projected onto a plane, along its normal.
///
/// # Under symmetry
///
/// Moves only ([`SymmetryClass::MovesOnly`](crate::SymmetryClass::MovesOnly)): on a cage with a symmetric component it
/// runs on the domain alone, whatever image of its elements is named. A vertex on a bounding plane keeps its place on
/// it, the two copies of a vertex on the half-planes of a radial symmetry move together, and the images follow from the
/// fold.
#[derive(Clone, Debug, PartialEq)]
pub struct FlattenParameters {
    /// The vertices to flatten; repeats count once. At least one.
    pub vertices: Vec<CageVertexId>,
    /// The plane to project onto, or the best-fit plane of the vertices: the plane through their centroid, normal to
    /// the direction in which they spread least ([`Scatter::plane_normal`]).
    pub plane: Option<Plane>,
}

/// Runs the tool Flatten. The vertices are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the vertices and the plane.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the vertices.
///
/// # Errors
/// [`CageError::TooFewElements`] for no vertex; [`CageError::DegenerateFit`] for the best fit of vertices that coincide,
/// lie on a line or spread equally in every direction, which have no best-fit plane. A frozen vertex gets its position
/// back from [`Cage::apply`](crate::Cage::apply).
///
/// # Cost
/// O(selected vertices).
pub(crate) fn run(
    cage: &Cage,
    parameters: &FlattenParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_vertices(cage, &parameters.vertices);
    let vertices = distinct(&parameters.vertices);
    if vertices.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let (origin, normal): (Vec3, Vec3) = match &parameters.plane {
        Some(plane) => (plane.frame().origin(), plane.frame().z()),
        None => {
            let scatter = Scatter::of(vertices.iter().map(|&v| (cage.vertex(v).position(), 1.0)));
            let normal = scatter.plane_normal().ok_or(CageError::DegenerateFit)?;
            (scatter.centre, normal)
        }
    };
    let mut builder = CageBuilder::new(cage);
    for &vertex in &vertices {
        let position = cage.vertex(vertex).position();
        builder.set_position(vertex, position - normal * (position - origin).dot(normal));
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
