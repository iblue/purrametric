//! Pull: vertices moved to the nearest point of the targets, as cage points or so that their limit points lie there.

use std::cmp::Ordering;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::ops::finite;
use crate::ops::limit::{layout_of, placed_vertices};
use crate::ops::support::moved;
use crate::source::GeometrySource;

/// The most rounds of the targets and the solve in the limit mode of Pull.
///
/// A round places the limit points at the nearest points of the targets to where they were. The nearest point of a surface
/// to a point on or near it is the same point again, so the new limit points are their own nearest points and one round
/// settles; the tests measured exactly 1 round for planes, spheres and cylinders, at offsets up to a twelfth of the radius.
/// Where the offset reaches a good part of a radius of curvature, or the vertices lie near the medial axis of the targets,
/// the nearest points move from round to round and settle slowly or not at all. The bound is sixteen times what settles at
/// once; a cage that has not settled by then is reported by [`CageError::PullDiverged`].
const PULL_ROUNDS_MAX: usize = 16;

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
/// targets of the limit points are the nearest points of the targets to the present limit points, and the vertices are
/// placed by the least-squares solve of [`Layout::solve_limit_points`](crate::Layout::solve_limit_points); this is repeated
/// with the nearest points to the new limit points until none of them is farther than the linear resolution from its
/// target. With an offset the limit points settle at that distance from the target, along its normal. Frozen vertices stay
/// and count as fixed in the solve; the vertices that are not chosen stay.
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
/// operation is all or none); in limit mode [`CageError::NoSurface`] where the cage has no surface,
/// [`CageError::Unreachable`] where a solve cannot bring a limit point to its target, and [`CageError::PullDiverged`]
/// with the vertex whose target moved the most if the targets do not settle within [`PULL_ROUNDS_MAX`] rounds;
/// [`CageError::PositionOutsideModel`] if a place leaves the model space.
///
/// # Cost
/// Cage: one answer of the targets per vertex. Limit: the layout (kept with the version of the cage) and per round one
/// answer of the targets per vertex and one solve; no surface is built.
pub(crate) fn run(
    cage: &Cage,
    parameters: &PullParameters,
    context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let offset = finite(parameters.offset, Parameter::Offset)?;
    let (chosen, free) = placed_vertices(cage, &parameters.vertices)?;
    let target_of = |vertex: CageVertexId, point: Vec3| {
        context
            .nearest_for(vertex, point)
            .map(|(foot, normal)| foot + normal * offset)
    };
    let topology = cage.topology();
    let mut builder = CageBuilder::new(cage);
    match parameters.mode {
        PullMode::Cage => {
            for &vertex in &chosen {
                let target = target_of(vertex, cage.vertex(vertex).position()).ok_or(CageError::NoTarget(vertex))?;
                builder.set_position(vertex, target);
            }
        }
        PullMode::Limit => {
            let layout = layout_of(cage)?;
            let mut positions = cage.positions();
            let targets_at = |positions: &[Vec3]| -> Result<Vec<Vec3>, CageError> {
                free.iter()
                    .map(|&vertex| {
                        let id = topology.vertex_id(vertex);
                        target_of(id, layout.limit_position(vertex, positions)).ok_or(CageError::NoTarget(id))
                    })
                    .collect()
            };
            let mut targets = targets_at(&positions)?;
            let mut settled = free.is_empty();
            let mut last_move = None;
            for _ in 0..PULL_ROUNDS_MAX {
                if settled {
                    break;
                }
                positions = layout.solve_limit_points(&positions, &free, &targets)?.positions;
                let next = targets_at(&positions)?;
                let mut farthest = (0, 0.0);
                for (k, (new, old)) in next.iter().zip(&targets).enumerate() {
                    let step = new.dist(*old);
                    if compare_exact(
                        step,
                        farthest.1,
                        "the moves of the targets are ordered only to name the largest",
                    ) == Ordering::Greater
                    {
                        farthest = (k, step);
                    }
                }
                settled = classify(farthest.1, LINEAR_RESOLUTION) != Comparison::Greater;
                last_move = Some(farthest.0);
                targets = next;
            }
            if !settled {
                let k = last_move.expect("a round ran");
                return Err(CageError::PullDiverged(topology.vertex_id(free[k])));
            }
            for &vertex in &free {
                builder.set_position(topology.vertex_id(vertex), positions[vertex.at()]);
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
