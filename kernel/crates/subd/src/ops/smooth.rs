//! Smooth: vertices move toward the average of their neighbours.

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageVertexId, VertexIndex};
use crate::kinds::VertexKind;
use crate::ops::Outcome;
use crate::ops::support::{distinct, in_range, moved, require_vertices};
use crate::source::GeometrySource;

/// The most steps of one smoothing.
///
/// Each step costs the valences of the selected vertices; a hundred steps of the whole of a cage of 10⁴ vertices are a
/// few 10⁶ operations. A number of steps beyond that moves the cage toward the limit that the steps converge to, which
/// the strength reaches in fewer steps.
pub const SMOOTH_STEPS_MAX: u32 = 100;

/// The parameters of the tool Smooth: the selected vertices move toward the average of their neighbours, step by step.
///
/// In every step each selected vertex moves by the strength toward the average of the positions its neighbours had at
/// the start of the step, the neighbours being the vertices at the other ends of its edges. A vertex on a crease or on
/// the boundary (its two sharp edges) uses its two neighbours along them, so that it slides along the crease and does
/// not leave it. A corner (a tagged corner, three or more sharp edges, or the turn of a crease around one face) stays.
/// A dart, where a crease ends, is smoothed with all its neighbours.
///
/// # Under symmetry
///
/// Moves only ([`SymmetryClass::MovesOnly`](crate::SymmetryClass::MovesOnly)): on a cage with a symmetric component it
/// runs on the domain alone, whatever image of its elements is named. A vertex on a bounding plane keeps its place on
/// it, the two copies of a vertex on the half-planes of a radial symmetry move together, and the images follow from the
/// fold.
#[derive(Clone, Debug, PartialEq)]
pub struct SmoothParameters {
    /// The vertices to smooth; repeats count once. At least one.
    pub vertices: Vec<CageVertexId>,
    /// How far a vertex moves toward the average in one step: above 0 and at most 1.
    pub strength: f64,
    /// The number of steps: 1 to [`SMOOTH_STEPS_MAX`].
    pub steps: u32,
}

/// Runs the tool Smooth. The vertices are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the vertices, the strength and the steps.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the vertices.
///
/// # Errors
/// [`CageError::TooFewElements`] for no vertex; [`CageError::ValueOutOfRange`] with [`Parameter::Strength`] for a strength
/// outside (0, 1]; [`CageError::CountOutOfRange`] with [`Parameter::Steps`] for 0 steps or more than
/// [`SMOOTH_STEPS_MAX`]. A frozen vertex gets its position back from [`Cage::apply`](crate::Cage::apply).
///
/// # Cost
/// O(steps · the sum of the valences of the selected vertices).
pub(crate) fn run(
    cage: &Cage,
    parameters: &SmoothParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let strength = in_range(parameters.strength, (0.0, false), 1.0, Parameter::Strength)?;
    if !(1..=SMOOTH_STEPS_MAX).contains(&parameters.steps) {
        return Err(CageError::CountOutOfRange(Parameter::Steps));
    }
    require_vertices(cage, &parameters.vertices);
    let vertices = distinct(&parameters.vertices);
    if vertices.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let topology = cage.topology();
    let mut positions: Vec<Vec3> = topology
        .vertex_ids()
        .iter()
        .map(|&v| cage.vertex(v).position())
        .collect();
    // For each selected vertex that moves, the dense indices of the neighbours it is averaged with.
    let mut moving: Vec<(VertexIndex, Vec<VertexIndex>)> = Vec::new();
    for &vertex in &vertices {
        let index = topology.vertex_index(vertex).expect("the cage holds the vertex");
        let kind = cage.vertex_kind(index);
        if kind.is_corner() {
            continue;
        }
        let ring = topology.ring(index);
        let along: Vec<_> = ring
            .spokes
            .iter()
            .copied()
            .filter(|&edge| kind != VertexKind::Crease || cage.is_sharp_edge(edge))
            .map(|edge| {
                let [a, b] = topology.edge_ends(edge);
                if a == index { b } else { a }
            })
            .collect();
        moving.push((index, along));
    }
    for _ in 0..parameters.steps {
        let before = positions.clone();
        for (index, neighbours) in &moving {
            let average = Vec3::centroid(neighbours.iter().map(|n| before[n.at()]));
            let here = before[index.at()];
            positions[index.at()] = here + (average - here) * strength;
        }
    }
    let mut builder = CageBuilder::new(cage);
    for (index, _) in &moving {
        builder.set_position(topology.vertex_id(*index), positions[index.at()]);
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
