//! Delete: faces are removed, and the vertices they leave pinched are split.

use std::collections::BTreeSet;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::{CageFaceId, CageVertexId};
use crate::ops::Outcome;
use crate::ops::support::{checked, require_edges, require_faces, require_vertices};
use crate::source::GeometrySource;

/// The parameters of the tool Delete: faces are removed.
///
/// The faces named are removed; an edge or a vertex named removes the faces around it. What the removal leaves
/// behind goes with it: edges and vertices without faces, and a vertex whose remaining faces fall into several fans
/// is split into one vertex per fan ([`CageBuilder::split_vertices`]).
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It moves nothing.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct DeleteParameters {
    /// What to delete: faces, edges (their faces) and vertices (the faces around them). At least one element.
    pub elements: Elements,
}

/// Runs the tool Delete. Nothing is selected: the faces beside the hole are not what the tool was about.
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
/// [`CageError::TooFewElements`] for an empty set. A frozen vertex that loses all its faces makes
/// [`Cage::apply`](crate::Cage::apply) fail with [`CageError::Frozen`].
///
/// # Cost
/// O(elements log elements).
pub(crate) fn run(
    cage: &Cage,
    parameters: &DeleteParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let Elements { vertices, edges, faces } = &parameters.elements;
    require_vertices(cage, vertices);
    require_edges(cage, edges);
    require_faces(cage, faces);
    if parameters.elements.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let mut doomed: BTreeSet<CageFaceId> = faces.iter().copied().collect();
    let topology = cage.topology();
    for &edge in edges {
        let index = topology.edge_index(edge).expect("the cage holds the edge");
        let (first, second) = topology.edge_faces(index);
        doomed.extend([Some(first), second].into_iter().flatten().map(|f| topology.face_id(f)));
    }
    for &vertex in vertices {
        let index = topology.vertex_index(vertex).expect("the cage holds the vertex");
        doomed.extend(topology.fan(index).map(|h| topology.face_id(topology.face(h))));
    }
    let mut builder = CageBuilder::new(cage);
    let mut touched: BTreeSet<CageVertexId> = BTreeSet::new();
    for &face in &doomed {
        touched.extend(cage.face(face).corners());
        builder.remove_face(face);
    }
    let touched: Vec<CageVertexId> = touched.into_iter().collect();
    builder.split_vertices(&touched, &[]);
    checked(builder.finish(), Elements::default())
}
