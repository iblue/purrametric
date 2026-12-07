//! Extrude: faces or boundary edges pushed out, with new faces around them.

use std::collections::BTreeMap;

use pm_numerics::{ANGULAR_RESOLUTION, Comparison, Vec3, classify};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId, VertexIndex};
use crate::ops::region::{self, Grouping, Shell, WallRuns, add_walls, copy_tags};
use crate::ops::{Outcome, direction, edge_index, face_set, finite};
use crate::source::GeometrySource;

/// The direction faces are extruded along.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ExtrudeDirection {
    /// Along the mean normal of the faces of the region at each vertex: the mean of their unit normals, normalized.
    Normal,
    /// Along one direction for every vertex; the vector is normalized, and must not be zero.
    Fixed(Vec3),
}

/// The parameters of the tool Extrude for faces.
///
/// The regions of the faces (see [`Grouping`]) move by `distance` along the direction; the vertices on the boundary of a
/// region are copied, and a quad per boundary edge joins the old vertices and the copies. A region that is a whole
/// closed component has no boundary: its vertices move and nothing is added.
#[derive(Clone, Debug, PartialEq)]
pub struct ExtrudeFacesParameters {
    /// The faces to extrude: at least one.
    pub faces: Vec<CageFaceId>,
    /// Whether faces that share an edge move as one region or each face moves alone.
    pub grouping: Grouping,
    /// The direction to move along.
    pub direction: ExtrudeDirection,
    /// The distance, in millimetres; any finite number: a negative one moves against the direction, and zero leaves the
    /// faces where they are and still adds the walls.
    pub distance: f64,
}

/// The direction boundary edges are extruded along.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EdgeDirection {
    /// Out of the surface, in the plane of the face beside each edge and perpendicular to it; at a vertex of two chosen
    /// edges the mean of the two, normalized.
    Outward,
    /// Along one direction for every vertex; the vector is normalized, and must not be zero.
    Fixed(Vec3),
}

/// The parameters of the tool Extrude for boundary edges.
///
/// Every vertex of the chosen edges is copied, and a quad per edge joins the edge and its copy. The copies of the edges
/// are the new boundary.
#[derive(Clone, Debug, PartialEq)]
pub struct ExtrudeEdgesParameters {
    /// The boundary edges to extrude: at least one.
    pub edges: Vec<CageEdgeId>,
    /// The direction to move along.
    pub direction: EdgeDirection,
    /// The distance, in millimetres; any finite number.
    pub distance: f64,
}

/// The mean of unit directions, normalized: where the mean has a length, the direction; where the directions cancel,
/// nothing.
pub(crate) fn mean_direction(sum: Vec3, count: usize) -> Option<Vec3> {
    let mean = sum * (1.0 / count as f64);
    match classify(mean.length(), ANGULAR_RESOLUTION) {
        Comparison::Greater => mean.normalized(),
        Comparison::Within | Comparison::Less => None,
    }
}

/// Runs the tool Extrude on faces: the regions of the faces move along the direction and are joined to the rest of the
/// cage by walls.
///
/// The faces keep their handles and numbers and are left selected; the vertices on the boundary of a region keep theirs
/// and the copies are new. The images of the sides of the faces carry the tags of the sides, the walls are bounded by the
/// old edges (which keep their tags) and by smooth edges. A frozen vertex on the boundary of a region stays and its copy
/// moves; a frozen vertex inside a region does not move.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the faces, their grouping, the direction and the distance.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::EmptySelection`] for no face, [`CageError::UnknownElement`] for a face the cage does not hold,
/// [`CageError::NotFinite`] for a distance that is not finite, [`CageError::ZeroDirection`] for a fixed direction of
/// length zero, [`CageError::FaceWithoutNormal`] for a face without area along its normal, [`CageError::NoNormal`] for a
/// vertex where the normals of the faces cancel, [`CageError::NotManifold`] for a region whose boundary touches itself
/// at a vertex, and the violations of [`Cage::check`] a result can have (a position outside the model space).
///
/// # Cost
/// O(faces of the regions · valence) and the check of the result.
pub(crate) fn run_faces(
    cage: &Cage,
    parameters: &ExtrudeFacesParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let distance = finite(parameters.distance, Parameter::Distance)?;
    let fixed = match parameters.direction {
        ExtrudeDirection::Normal => None,
        ExtrudeDirection::Fixed(direction_vector) => Some(direction(direction_vector, Parameter::Direction)?),
    };
    let faces = face_set(cage, &parameters.faces)?;
    let topology = cage.topology();
    let shells = region::shells(topology, &faces, parameters.grouping)?;
    let mut displacement = |k: usize, vertex: VertexIndex| -> Result<Vec3, CageError> {
        if let Some(fixed) = fixed {
            return Ok(fixed * distance);
        }
        Ok(mean_normal(cage, &shells[k], vertex)? * distance)
    };
    let (built, moved) = region::raise(cage, &shells, &mut displacement)?;
    Outcome::checked(built, moved)
}

/// The mean normal of the faces of a region at a vertex.
///
/// # Errors
/// [`CageError::FaceWithoutNormal`] for a face of the region at the vertex without a normal, [`CageError::NoNormal`] if
/// the normals cancel.
fn mean_normal(cage: &Cage, shell: &Shell, vertex: VertexIndex) -> Result<Vec3, CageError> {
    let topology = cage.topology();
    let mut sum = Vec3::ZERO;
    let mut count = 0;
    for face in topology.vertex_faces(vertex) {
        if !shell.contains(face) {
            continue;
        }
        let normal = cage
            .face_normal(face)
            .ok_or(CageError::FaceWithoutNormal(topology.face_id(face)))?;
        sum = sum + normal;
        count += 1;
    }
    mean_direction(sum, count).ok_or(CageError::NoNormal(topology.vertex_id(vertex)))
}

/// Runs the tool Extrude on boundary edges: every vertex of the chosen edges is copied, and a quad per edge joins the edge
/// and its copy.
///
/// The copies of the edges carry the tags of the edges; the edges that join a vertex to its copy are smooth. The
/// selection is the copies of the edges, so that a drag continues the extrusion. A frozen vertex of a chosen edge stays and
/// its copy moves.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the edges, the direction and the distance.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::EmptySelection`] for no edge, [`CageError::UnknownElement`] for an edge the cage does not hold,
/// [`CageError::NotBoundary`] for an edge with two faces, [`CageError::NotFinite`] for a distance that is not finite,
/// [`CageError::ZeroDirection`] for a fixed direction of length zero, [`CageError::FaceWithoutNormal`] for a face beside a
/// chosen edge without area, [`CageError::NoNormal`] for a vertex where the outward directions of its two chosen edges
/// cancel, and the violations of [`Cage::check`] a result can have.
///
/// # Cost
/// O(edges) and the check of the result.
pub(crate) fn run_edges(
    cage: &Cage,
    parameters: &ExtrudeEdgesParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let distance = finite(parameters.distance, Parameter::Distance)?;
    let fixed = match parameters.direction {
        EdgeDirection::Outward => None,
        EdgeDirection::Fixed(direction_vector) => Some(direction(direction_vector, Parameter::Direction)?),
    };
    let topology = cage.topology();
    let mut edges = parameters
        .edges
        .iter()
        .map(|&edge| edge_index(cage, edge))
        .collect::<Result<Vec<_>, _>>()?;
    edges.sort_unstable();
    edges.dedup();
    if edges.is_empty() {
        return Err(CageError::EmptySelection);
    }
    let mut boundary = Vec::with_capacity(edges.len());
    for &edge in &edges {
        if !topology.is_boundary_edge(edge) {
            return Err(CageError::NotBoundary(topology.edge_id(edge)));
        }
        boundary.push(topology.edge_half_edge(edge));
    }
    // The outward directions summed at the vertices of the chosen edges, and how many edges contributed.
    let mut sums: BTreeMap<VertexIndex, (Vec3, usize)> = BTreeMap::new();
    for &h in &boundary {
        let outward = match fixed {
            Some(fixed) => fixed,
            None => -cage
                .inward_direction(h)
                .ok_or(CageError::FaceWithoutNormal(topology.face_id(topology.face(h))))?,
        };
        for end in [topology.origin(h), topology.target(h)] {
            let entry = sums.entry(end).or_insert((Vec3::ZERO, 0));
            entry.0 = entry.0 + outward;
            entry.1 += 1;
        }
    }
    let mut builder = CageBuilder::new(cage);
    let mut copies: BTreeMap<VertexIndex, CageVertexId> = BTreeMap::new();
    for (&vertex, &(sum, count)) in &sums {
        let way = match fixed {
            Some(fixed) => fixed,
            None => mean_direction(sum, count).ok_or(CageError::NoNormal(topology.vertex_id(vertex)))?,
        };
        copies.insert(vertex, builder.add_vertex(cage.position_at(vertex) + way * distance));
    }
    let image = |vertex: VertexIndex| {
        copies
            .get(&vertex)
            .copied()
            .unwrap_or_else(|| topology.vertex_id(vertex))
    };
    add_walls(&mut builder, topology, &boundary, &image, WallRuns::AgainstHalfEdge);
    copy_tags(cage, &mut builder, boundary.iter().copied(), &image);
    let mut selection = Elements::default();
    for &h in &boundary {
        let (a, b) = (image(topology.origin(h)), image(topology.target(h)));
        selection.edges.push(
            builder
                .edge_between(a, b)
                .expect("the wall holds the image of its edge"),
        );
    }
    Outcome::checked(builder.finish(), selection)
}

#[cfg(test)]
#[path = "extrude_tests.rs"]
mod tests;
