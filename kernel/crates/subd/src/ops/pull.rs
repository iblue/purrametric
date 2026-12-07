//! Pull: vertices moved to the nearest point of the targets, as cage points or so that their limit points lie there.

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::CageVertexId;
use crate::ops::finite;
use crate::ops::limit::{layout_of, placed_vertices};
use crate::ops::support::moved;
use crate::ops::Outcome;
use crate::source::GeometrySource;

/// What of a vertex lies on the target after Pull.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PullMode {
    /// The vertex itself: every chosen vertex moves to the nearest point of the targets, plus the offset along the
    /// normal of the target there.
    Cage,
    /// The limit point of the vertex: the chosen vertices are placed so that their limit points lie at the nearest point
    /// of the targets, plus the offset along the normal there, and so that the surface lies on the target at them.
    Limit,
}

/// The parameters of the tool Pull: chosen vertices are moved onto the targets the geometry source of the operation
/// stands for.
///
/// The targets are what [`GeometrySource::nearest`] answers for: Faces and Bodies the session chose. In
/// [`PullMode::Cage`] a vertex goes to the nearest point of the targets to its position. In [`PullMode::Limit`] the
/// solve of [`Layout::solve_limit_points`](crate::Layout::solve_limit_points) asks the targets in every round for the
/// nearest point to the present limit point of each vertex, so a vertex slides until its limit point is at the foot of
/// its own limit point on the target; with an offset the limit point settles at the distance of the offset from the
/// target, along its normal. Frozen vertices stay and count as fixed in the solve; the vertices that are not chosen stay.
#[derive(Clone, Debug, PartialEq)]
pub struct PullParameters {
    /// The vertices to pull; repeats count once. At least one.
    pub vertices: Vec<CageVertexId>,
    /// Whether the vertex or its limit point is put on the target.
    pub mode: PullMode,
    /// The distance from the target, along its normal there, in millimetres; any finite number, which is negative to
    /// go against the normal.
    pub offset: f64,
}

/// Runs the tool Pull. The chosen vertices are left selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the vertices, the mode and the offset.
/// - `context`: the targets.
///
/// # Preconditions
/// The cage holds the vertices; `context` answers with finite points and unit normals.
///
/// # Errors
/// [`CageError::EmptySelection`] for no vertex; [`CageError::NotFinite`] for an offset that is not finite;
/// [`CageError::NoTarget`] with the first vertex the targets have no answer for (the tool then changes nothing: an
/// operation is all or none); in limit mode [`CageError::NoSurface`] where the cage has no surface and
/// [`CageError::PullDiverged`] if the iteration does not settle within [`PULL_STEPS_MAX`](crate::PULL_STEPS_MAX) rounds;
/// [`CageError::PositionOutsideModel`] if a place leaves the model space.
///
/// # Cost
/// Cage: one answer of the targets per vertex. Limit: the layout (kept with the version of the cage) and at most
/// `PULL_STEPS_MAX` rounds of one answer per vertex and the terms of its stencil; no surface is built.
pub(crate) fn run(
    cage: &Cage,
    parameters: &PullParameters,
    context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let offset = finite(parameters.offset, Parameter::Offset)?;
    let (chosen, free) = placed_vertices(cage, &parameters.vertices)?;
    let target_of = |point: Vec3| context.nearest(point).map(|(foot, normal)| foot + normal * offset);
    let topology = cage.topology();
    let mut builder = CageBuilder::new(cage);
    match parameters.mode {
        PullMode::Cage => {
            for &vertex in &chosen {
                let target =
                    target_of(cage.vertex(vertex).position()).ok_or(CageError::NoTarget(vertex))?;
                builder.set_position(vertex, target);
            }
        }
        PullMode::Limit => {
            let layout = layout_of(cage)?;
            let positions = cage.positions();
            let solution = layout.solve_limit_points(&positions, &free, |_, limit| target_of(limit))?;
            for &vertex in &free {
                builder.set_position(topology.vertex_id(vertex), solution.positions[vertex.at()]);
            }
        }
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
