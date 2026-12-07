//! Freeze and Unfreeze: vertices are locked against every operation, and unlocked.

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::ops::support::{distinct, moved, require_vertices};
use crate::source::GeometrySource;

/// The parameters of the tools Freeze and Unfreeze: the vertices to lock or unlock.
///
/// A frozen vertex is neither moved nor removed by any operation ([`Cage::apply`](crate::Cage::apply) gives it its
/// position back and refuses the operation that removes it). Freezing a frozen vertex, or unfreezing one that is not,
/// leaves it as it is.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It changes tags only.
#[derive(Clone, Debug, PartialEq)]
pub struct FreezeParameters {
    /// The vertices; repeats count once. At least one.
    pub vertices: Vec<CageVertexId>,
}

/// Runs the tool Freeze: the vertices are locked. They are selected.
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
/// [`CageError::TooFewElements`] for no vertex.
///
/// # Cost
/// O(size of the set log elements).
pub(crate) fn run_freeze(
    cage: &Cage,
    parameters: &FreezeParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    set(cage, parameters, true)
}

/// Runs the tool Unfreeze: the vertices are unlocked. They are selected.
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
/// [`CageError::TooFewElements`] for no vertex.
///
/// # Cost
/// O(size of the set log elements).
pub(crate) fn run_unfreeze(
    cage: &Cage,
    parameters: &FreezeParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    set(cage, parameters, false)
}

/// Sets the frozen flag of the vertices.
fn set(cage: &Cage, parameters: &FreezeParameters, frozen: bool) -> Result<Outcome, CageError> {
    require_vertices(cage, &parameters.vertices);
    let vertices = distinct(&parameters.vertices);
    if vertices.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let mut builder = CageBuilder::new(cage);
    for &vertex in &vertices {
        builder.set_frozen(vertex, frozen);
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
