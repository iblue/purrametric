//! Pull: vertices moved to the nearest point of the targets, as cage points or so that their limit points lie there.

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::ops::finite;
use crate::ops::limit::{layout_of, placed_vertices};
use crate::ops::support::moved;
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
///
/// # Examples
/// ```
/// use pm_geometry::Frame;
/// use pm_numerics::Vec3;
/// use pm_subd::{Anchor, Cage, CageOp, GeometrySource, Placement, PlaneParameters, PullMode, PullParameters};
///
/// /// The plane z = -1, facing up.
/// struct Floor;
/// impl GeometrySource for Floor {
///     fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
///         Some((Vec3::new(point.x, point.y, -1.0), Vec3::Z))
///     }
/// }
///
/// let plane = CageOp::Plane(PlaneParameters {
///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
///     length: 2.0,
///     width: 2.0,
///     faces: [2, 2],
/// });
/// let sheet = Cage::new().apply(&plane, &Floor).expect("a plane").cage;
/// let middle = sheet.vertex_by_number(5).expect("the middle vertex");
/// let op = CageOp::Pull(PullParameters { vertices: vec![middle], mode: PullMode::Cage, offset: 0.5 });
/// let applied = sheet.apply(&op, &Floor).expect("the floor answers");
/// // The vertex is on the floor plus the offset along the normal of the floor.
/// assert!((applied.cage.vertex(middle).position().z + 0.5).abs() < 1e-12);
/// ```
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
                let target = target_of(cage.vertex(vertex).position()).ok_or(CageError::NoTarget(vertex))?;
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
