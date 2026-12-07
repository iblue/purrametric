//! Subdivide: faces split as one refinement step splits them.

use std::collections::BTreeSet;

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::{CageFaceId, CageVertexId, EdgeIndex, FaceIndex, VertexIndex};
use crate::ops::splits::EdgeSplits;
use crate::ops::{Outcome, face_set};
use crate::refine::Mesh;
use crate::sharpness::Sharpness;
use crate::source::GeometrySource;

/// Where on an edge the point of a subdivision lies: in the middle.
const MIDDLE: f64 = 0.5;

/// What Subdivide keeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SubdivideKind {
    /// The cage is kept: the vertices stay where they are, every edge point is the middle of its edge and every face
    /// point the average of the corners of its face, and every piece of an edge keeps the tag of the edge. Any faces may
    /// be chosen; the faces beside them get the edge points as corners.
    Simple,
    /// The surface is kept: the faces are subdivided as one refinement step of the rules of the surface subdivides them,
    /// with the vertices moved to their points of that step, the edge points and face points by the rules of the step
    /// and the pieces of an edge tagged as the step tags them (a semi-sharp tag is one step shorter). Only whole
    /// components may be chosen; the refinement of the result is the second refinement of the cage.
    Exact,
}

/// The parameters of the tool Subdivide.
///
/// Every chosen face of n sides is replaced by n quads that meet at a new vertex, the face point, with a new vertex on
/// each side, the edge point.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. What it builds or moves follows from the faces
/// and edges it works on and from distances measured in them, so it is the same on every image and no image can enter
/// the domain.
#[derive(Clone, Debug, PartialEq)]
pub struct SubdivideParameters {
    /// The faces to subdivide: at least one.
    pub faces: Vec<CageFaceId>,
    /// Whether the cage or the surface is kept.
    pub kind: SubdivideKind,
}

/// Runs the tool Subdivide.
///
/// The edge points are numbered first, in the order of the edges, then the face points in the order of the faces: the order
/// of the points of a refined mesh. The first of the quads a face becomes, the one at its first corner, keeps the number of
/// the face. A new edge is smooth; the pieces of an edge are tagged as the kind says. The new quads are left selected.
/// A frozen vertex stays where it is, so that an exact subdivision that would have moved it is no longer exact.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the faces and the kind.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::EmptySelection`] for no face, [`CageError::UnknownElement`] for a face the cage does not hold,
/// [`CageError::ExactNeedsComponent`] naming a face of a component that is touched but not chosen whole (for the exact
/// kind), [`CageError::FaceTooManyCorners`] for a face beside the chosen ones that would get more than the most corners,
/// and the violations of [`Cage::check`] a result can have.
///
/// # Cost
/// O(size of the cage) for the exact kind (it refines the whole cage once), O(chosen faces · sides) for the simple one;
/// then the check of the result.
pub(crate) fn run(
    cage: &Cage,
    parameters: &SubdivideParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let faces = face_set(cage, &parameters.faces)?;
    let topology = cage.topology();
    if parameters.kind == SubdivideKind::Exact {
        let chosen: BTreeSet<usize> = faces.iter().map(|&face| topology.component_of(face)).collect();
        let first_left_out = (0..topology.face_count())
            .map(FaceIndex::from_at)
            .find(|&face| chosen.contains(&topology.component_of(face)) && faces.binary_search(&face).is_err());
        if let Some(face) = first_left_out {
            return Err(CageError::ExactNeedsComponent(topology.face_id(face)));
        }
    }
    // The points of the refinement, for the exact kind: vertex points, then edge points, then face points.
    let refined = (parameters.kind == SubdivideKind::Exact)
        .then(|| Mesh::from_cage(cage, |id, _| cage.vertex(id).position()).refine());
    let (vertex_count, edge_count) = (topology.vertex_count(), topology.edge_count());

    let mut builder = CageBuilder::new(cage);
    // The edges of the chosen faces each get a point, in the order of the edges.
    let edges: BTreeSet<EdgeIndex> = faces
        .iter()
        .flat_map(|&face| topology.face_half_edges(face).map(|h| topology.edge(h)))
        .collect();
    let mut splits = EdgeSplits::new();
    for &edge in &edges {
        let at = match &refined {
            Some(refined) => refined.mesh.points()[vertex_count + edge.at()],
            None => EdgeSplits::point_on_edge(cage, edge, MIDDLE),
        };
        splits.insert(edge, MIDDLE, builder.add_vertex(at));
    }
    // Then the point of every face.
    let mut face_points = Vec::with_capacity(faces.len());
    for &face in &faces {
        let at = match &refined {
            Some(refined) => refined.mesh.points()[vertex_count + edge_count + face.at()],
            None => average(cage, topology.face_vertices(face)),
        };
        face_points.push(builder.add_vertex(at));
    }
    if let Some(refined) = &refined {
        // The vertices of the chosen components move to their points of the step.
        let moving: BTreeSet<VertexIndex> = faces.iter().flat_map(|&face| topology.face_vertices(face)).collect();
        for vertex in moving {
            builder.set_position(topology.vertex_id(vertex), refined.mesh.points()[vertex.at()]);
        }
    }

    let mut selection = Elements::default();
    for (&face, &centre) in faces.iter().zip(&face_points) {
        let ring = splits_around(&splits, cage, face);
        let n = ring.len();
        for (i, &(corner, _)) in ring.iter().enumerate() {
            let (here, before) = (ring[i].1, ring[(i + n - 1) % n].1);
            let quad = [corner, here, centre, before];
            let id = if i == 0 {
                let id = topology.face_id(face);
                builder.replace_face(id, &quad);
                id
            } else {
                builder.add_face(&quad)
            };
            selection.faces.push(id);
        }
    }
    let rebuilt: BTreeSet<FaceIndex> = faces.iter().copied().collect();
    splits.insert_into_faces(cage, &mut builder, &rebuilt)?;
    let inherit: fn(Sharpness) -> Sharpness = match parameters.kind {
        SubdivideKind::Simple => |tag| tag,
        SubdivideKind::Exact => Sharpness::after_step,
    };
    splits.tag_pieces(cage, &mut builder, inherit);
    Outcome::checked(builder.finish(), selection)
}

/// The average of vertices: the face point of a face, whose corners all weigh the same.
fn average(cage: &Cage, corners: impl Iterator<Item = VertexIndex>) -> Vec3 {
    let (sum, count) = corners.fold((Vec3::ZERO, 0usize), |(sum, count), v| {
        (sum + cage.position_at(v), count + 1)
    });
    sum * (1.0 / count as f64)
}

/// The corners of a face with the point of the side that follows each: (corner, point of the side from it to the next).
fn splits_around(splits: &EdgeSplits, cage: &Cage, face: FaceIndex) -> Vec<(CageVertexId, CageVertexId)> {
    let topology = cage.topology();
    topology
        .face_half_edges(face)
        .map(|h| {
            let (_, point) = splits.on_edge(topology.edge(h))[0];
            (topology.vertex_id(topology.origin(h)), point)
        })
        .collect()
}

#[cfg(test)]
#[path = "subdivide_tests.rs"]
mod tests;
