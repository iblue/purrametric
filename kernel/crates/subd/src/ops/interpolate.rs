//! Interpolate: the cage changed so that the surface passes through the positions the chosen vertices have now.

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::ops::limit::{layout_of, placed_vertices};
use crate::ops::support::moved;
use crate::source::GeometrySource;

/// The parameters of the tool Interpolate: the surface is to pass through the positions the chosen vertices have now.
///
/// The positions of the chosen vertices change so that their limit points are the positions they have before the tool,
/// as far as the least-squares solve of [`Layout::solve_limit_points`](crate::Layout::solve_limit_points) reaches them;
/// every other vertex stays. A frozen vertex stays too, and its limit point is whatever the others make it. Where the
/// limit points of the chosen vertices cannot be placed independently (the limit map has a null space: the alternating
/// mode of the corners of a cube moves none of them) and a position has a part there, the tool fails with
/// [`CageError::Unreachable`]; where they can, the vertices move the least that places them.
///
/// # Examples
/// ```
/// use pm_geometry::Frame;
/// use pm_numerics::Vec3;
/// use pm_subd::{Anchor, Cage, CageBuilder, CageOp, InterpolateParameters, NoGeometry, Placement, PlaneParameters};
///
/// let plane = CageOp::Plane(PlaneParameters {
///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
///     length: 4.0,
///     width: 4.0,
///     faces: [4, 4],
/// });
/// let flat = Cage::new().apply(&plane, &NoGeometry).expect("a plane").cage;
/// // Lift the middle vertex by 1: the surface lies below it, for the vertices around it stay flat.
/// let middle = flat.vertex_by_number(13).expect("the middle vertex");
/// let mut builder = CageBuilder::new(&flat);
/// builder.set_position(middle, Vec3::new(2.0, 2.0, 1.0));
/// let lifted = builder.finish().cage;
/// // Interpolate raises the cage point until the surface reaches the height 1: the mask of the vertex weights it by 16/36.
/// let op = CageOp::Interpolate(InterpolateParameters { vertices: vec![middle] });
/// let applied = lifted.apply(&op, &NoGeometry).expect("the surface passes through the vertex");
/// assert!((applied.cage.vertex(middle).position().z - 36.0 / 16.0).abs() < 1e-4);
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct InterpolateParameters {
    /// The vertices the surface is to pass through; repeats count once. At least one.
    pub vertices: Vec<CageVertexId>,
}

/// Runs the tool Interpolate: the chosen vertices are placed by one least-squares solve with their present positions as
/// the targets of their limit points. The chosen vertices are left selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the vertices.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the vertices.
///
/// # Errors
/// [`CageError::EmptySelection`] for no vertex; [`CageError::NoSurface`] where the cage has no surface;
/// [`CageError::Unreachable`] with the vertex whose limit point misses its position most, if one misses by more than
/// the linear resolution; [`CageError::PositionOutsideModel`] if a place leaves the model space.
///
/// # Cost
/// The layout of the cage (kept with its version) and the solve over the stencils of the chosen vertices; no surface is
/// built.
pub(crate) fn run(
    cage: &Cage,
    parameters: &InterpolateParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let (chosen, free) = placed_vertices(cage, &parameters.vertices)?;
    let layout = layout_of(cage)?;
    let positions = cage.positions();
    let targets: Vec<Vec3> = free.iter().map(|vertex| positions[vertex.at()]).collect();
    let solution = layout.solve_limit_points(&positions, &free, &targets)?;
    let topology = cage.topology();
    let mut builder = CageBuilder::new(cage);
    for &vertex in &free {
        builder.set_position(topology.vertex_id(vertex), solution.positions[vertex.at()]);
    }
    moved(
        builder.finish().cage,
        Elements::default(),
        Elements {
            vertices: chosen,
            ..Elements::default()
        },
    )
}
