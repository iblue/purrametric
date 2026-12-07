//! Transform: vertices are moved, turned and scaled by a motion, with the neighbourhood following softly on request.

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::ops::motion::Motion;
use crate::ops::soft::SoftSelection;
use crate::ops::support::{moved, require_edges, require_faces, require_vertices};
use crate::source::GeometrySource;

/// The space the motion of the tool Transform is given in: what its directions mean.
///
/// Rule: a motion is a translation, a rotation about an axis through a point or a scaling along three axes about a
/// point; the space says in which axes its directions (the offset, the axis of the rotation, the axes of the scaling)
/// are given. The points (the pivot, the centre) are points of the world in every space.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TransformSpace {
    /// The directions are vectors of the world. The caller turns every other space (the view, the selection) into this
    /// one: those have one set of axes for the whole selection.
    World,
    /// The directions are coordinates in the frame of each vertex that moves ([`Cage::vertex_frames`]: the limit point of
    /// the vertex, the normal of the surface there, the first edge of the vertex): every vertex moves by the motion
    /// with its own axes ([`Motion::in_frame`]), so that a translation along z moves each vertex along its own normal.
    /// A vertex that follows a soft selection moves in its own frame as well.
    Normal,
}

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
/// fold. In the space [`TransformSpace::Normal`] the elements of an image are moved as their sources, in the frames of
/// the sources: the coordinates are not carried to the domain, only the points of the motion are.
#[derive(Clone, Debug, PartialEq)]
pub struct TransformParameters {
    /// What is selected; at least one element.
    pub elements: Elements,
    /// The motion.
    pub motion: Motion,
    /// The vertices around the selection that follow, or none.
    pub soft: Option<SoftSelection>,
    /// The space the directions of the motion are given in.
    pub space: TransformSpace,
}

/// Runs the tool Transform. The selection is left selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the selection, the motion, the soft selection and the space of the motion.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the elements.
///
/// # Errors
/// [`CageError::TooFewElements`] for an empty selection; [`CageError::ValueOutOfRange`] with
/// [`Parameter::Motion`](crate::Parameter::Motion) for a motion with no usable numbers; the errors of
/// [`Cage::soft_weights`]; in the space [`TransformSpace::Normal`] the errors of [`Cage::vertex_frames`]
/// ([`CageError::NoSurface`], [`CageError::NoNormal`]); [`CageError::PositionOutsideModel`] or
/// [`CageError::PositionNotFinite`] if a vertex would leave the model space. A frozen vertex gets its position back from
/// [`Cage::apply`](crate::Cage::apply).
///
/// # Cost
/// O(selection), with a soft selection O(E log V) more, in the space Normal a conversion of the cage more.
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
    // The frame of every vertex that moves, in the order of `weights`, in the space Normal.
    let frames = match parameters.space {
        TransformSpace::World => None,
        TransformSpace::Normal => {
            let moved: Vec<CageVertexId> = weights.iter().map(|&(vertex, _)| vertex).collect();
            Some(cage.vertex_frames(&moved)?)
        }
    };
    let full = parameters.motion.map();
    let mut builder = CageBuilder::new(cage);
    for (at, &(vertex, weight)) in weights.iter().enumerate() {
        let position = cage.vertex(vertex).position();
        let is_selected = selected.binary_search(&vertex).is_ok();
        let image = match (&frames, is_selected) {
            (None, true) => full.apply(position),
            (None, false) => parameters.motion.weighted(weight).map().apply(position),
            (Some(frames), _) => {
                let motion = if is_selected {
                    parameters.motion
                } else {
                    parameters.motion.weighted(weight)
                };
                motion.in_frame(&frames[at]).map().apply(position)
            }
        };
        builder.set_position(vertex, image);
    }
    moved(builder.finish().cage, Elements::default(), parameters.elements.clone())
}
