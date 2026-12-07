//! Crease and Uncrease: the tags that make edges sharp and vertices corners, and take them away.

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::{CageEdgeId, CageVertexId};
use crate::ops::Outcome;
use crate::ops::support::{distinct, moved, require_edges, require_vertices};
use crate::sharpness::Sharpness;
use crate::source::GeometrySource;

/// The parameters of the tools Crease and Uncrease: the edges and the vertices to tag.
///
/// Crease makes the edges `Crease` and the vertices corners. Uncrease makes the edges `Smooth` (whatever sharpness they
/// had, semi-sharp included) and removes the corner tag of the vertices. An element that has the tag already stays as
/// it is.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It changes tags only.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct CreaseParameters {
    /// The edges to tag; repeats count once.
    pub edges: Vec<CageEdgeId>,
    /// The vertices to tag; repeats count once.
    pub vertices: Vec<CageVertexId>,
}

/// Runs the tool Crease: the edges become sharp and the vertices corners. The elements are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the elements.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the elements.
///
/// # Errors
/// [`CageError::TooFewElements`] for no element.
///
/// # Cost
/// O(size of the set log elements).
pub(crate) fn run_crease(
    cage: &Cage,
    parameters: &CreaseParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    tag(cage, parameters, Sharpness::Crease, true)
}

/// Runs the tool Uncrease: the edges become smooth and the vertices lose their corner tag. The elements are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the elements.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the elements.
///
/// # Errors
/// [`CageError::TooFewElements`] for no element.
///
/// # Cost
/// O(size of the set log elements).
pub(crate) fn run_uncrease(
    cage: &Cage,
    parameters: &CreaseParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    tag(cage, parameters, Sharpness::Smooth, false)
}

/// Gives the edges the sharpness and the vertices the corner tag.
fn tag(cage: &Cage, parameters: &CreaseParameters, sharpness: Sharpness, corner: bool) -> Result<Outcome, CageError> {
    require_edges(cage, &parameters.edges);
    require_vertices(cage, &parameters.vertices);
    let (edges, vertices) = (distinct(&parameters.edges), distinct(&parameters.vertices));
    if edges.is_empty() && vertices.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let mut builder = CageBuilder::new(cage);
    for &edge in &edges {
        builder.set_sharpness(edge, sharpness);
    }
    for &vertex in &vertices {
        builder.set_corner(vertex, corner);
    }
    moved(
        builder.finish().cage,
        Elements::default(),
        Elements {
            vertices,
            edges,
            faces: Vec::new(),
        },
    )
}
