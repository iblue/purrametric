//! Transform: vertices are moved, turned and scaled by a motion, with the neighbourhood following softly on request.

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ops::Outcome;
use crate::ops::motion::Motion;
use crate::ops::soft::SoftSelection;
use crate::ops::support::{moved, require_edges, require_faces, require_vertices};
use crate::source::GeometrySource;

/// The parameters of the tool Transform: the selected vertices, edges and faces are moved by a motion.
///
/// The vertices of the selection (its vertices, the ends of its edges, the corners of its faces) move by the motion.
/// With a soft selection every other vertex within its reach follows by the motion scaled by its weight
/// ([`Motion::weighted`]).
///
/// # Under symmetry
///
/// Moves only ([`SymmetryClass::MovesOnly`](crate::SymmetryClass::MovesOnly)): on a cage with a symmetric component it
/// runs on the domain alone, whatever image of its elements is named. A vertex on a bounding plane keeps its place on
/// it, the two copies of a vertex on the half-planes of a radial symmetry move together, and the images follow from the
/// fold.
#[derive(Clone, Debug, PartialEq)]
pub struct TransformParameters {
    /// What is selected; at least one element.
    pub elements: Elements,
    /// The motion.
    pub motion: Motion,
    /// The vertices around the selection that follow, or none.
    pub soft: Option<SoftSelection>,
}

/// Runs the tool Transform. The selection is left selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the selection, the motion and the soft selection.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the elements.
///
/// # Errors
/// [`CageError::TooFewElements`] for an empty selection; [`CageError::ValueOutOfRange`] with
/// [`Parameter::Motion`](crate::Parameter::Motion) for a motion with no usable numbers; the errors of
/// [`Cage::soft_weights`]; [`CageError::PositionOutsideModel`] or [`CageError::PositionNotFinite`] if a vertex would
/// leave the model space. A frozen vertex gets its position back from [`Cage::apply`](crate::Cage::apply).
///
/// # Cost
/// O(selection), with a soft selection O(E log V) more.
pub(crate) fn run(
    cage: &Cage,
    parameters: &TransformParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let Elements { vertices, edges, faces } = &parameters.elements;
    require_vertices(cage, vertices);
    require_edges(cage, edges);
    require_faces(cage, faces);
    parameters.motion.check()?;
    let selected = cage.vertices_of(&parameters.elements);
    if selected.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let weights = match &parameters.soft {
        Some(soft) => cage.soft_weights(&selected, soft)?,
        None => selected.iter().map(|&v| (v, 1.0)).collect(),
    };
    let full = parameters.motion.map();
    let mut builder = CageBuilder::new(cage);
    for (vertex, weight) in weights {
        let position = cage.vertex(vertex).position();
        let image = if selected.binary_search(&vertex).is_ok() {
            full.apply(position)
        } else {
            parameters.motion.weighted(weight).map().apply(position)
        };
        builder.set_position(vertex, image);
    }
    moved(builder.finish().cage, Elements::default(), parameters.elements.clone())
}
