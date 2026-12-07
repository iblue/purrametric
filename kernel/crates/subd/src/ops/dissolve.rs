//! Dissolve: edges and vertices are removed and the faces around them are joined into one.

use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::DisjointSets;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId, FaceIndex, HalfEdgeIndex, VertexIndex};
use crate::ops::Outcome;
use crate::ops::support::{distinct, require_edges, require_vertices, tidied};
use crate::sharpness::FACE_SIDES_MAX;
use crate::source::GeometrySource;

/// The parameters of the tool Dissolve: edges and vertices are removed, and the faces around them become one.
///
/// A dissolved edge joins its two faces. A dissolved vertex joins all the faces around it; if it lies on the boundary,
/// it also leaves the boundary of the face it joined, the two boundary edges at it becoming one. Faces that are joined
/// through several dissolved elements form one face: the face that has the boundary of all of them, in the direction of
/// the faces, and keeps the number of the joined face with the smallest number. The vertices that are left with two
/// edges inside the surface go too ([`CageBuilder::remove_two_valent_vertices`]).
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It moves nothing.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct DissolveParameters {
    /// The edges to dissolve, each an inner edge.
    pub edges: Vec<CageEdgeId>,
    /// The vertices to dissolve.
    pub vertices: Vec<CageVertexId>,
}

/// Runs the tool Dissolve. The joined faces are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the edges and the vertices.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the edges and the vertices.
///
/// # Errors
/// [`CageError::TooFewElements`] for no element; [`CageError::NotInner`] for an edge with one face;
/// [`CageError::WouldPinch`] if the joined faces have no boundary, or a boundary that is not one simple cycle (it touches
/// itself at the vertex, or surrounds a hole through it), or fewer than three vertices are left;
/// [`CageError::FaceTooManyCorners`] if the joined face would have more than [`FACE_SIDES_MAX`] corners;
/// [`CageError::NotManifold`] if the result is not a manifold surface (a joined face runs along an edge another face
/// already has on the same side). A frozen vertex that is dissolved makes [`Cage::apply`](crate::Cage::apply) fail with
/// [`CageError::Frozen`].
///
/// # Cost
/// O(elements log elements).
pub(crate) fn run(
    cage: &Cage,
    parameters: &DissolveParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_edges(cage, &parameters.edges);
    require_vertices(cage, &parameters.vertices);
    let (edges, vertices) = (distinct(&parameters.edges), distinct(&parameters.vertices));
    if edges.is_empty() && vertices.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let topology = cage.topology();
    let mut sets = DisjointSets::new(topology.face_count());
    for &edge in &edges {
        let index = topology.edge_index(edge).expect("the cage holds the edge");
        let (first, Some(second)) = topology.edge_faces(index) else {
            return Err(CageError::NotInner(edge));
        };
        sets.union(first.at(), second.at());
    }
    let mut dropped: BTreeSet<VertexIndex> = BTreeSet::new();
    for &vertex in &vertices {
        let index = topology.vertex_index(vertex).expect("the cage holds the vertex");
        dropped.insert(index);
        let around: Vec<FaceIndex> = topology.fan(index).map(|h| topology.face(h)).collect();
        for pair in around.windows(2) {
            sets.union(pair[0].at(), pair[1].at());
        }
    }
    let mut builder = CageBuilder::new(cage);
    let mut joined: Vec<CageFaceId> = Vec::new();
    for group in sets.groups() {
        let touches_dropped = group.iter().any(|&f| {
            topology
                .face_vertices(FaceIndex::from_at(f))
                .any(|v| dropped.contains(&v))
        });
        if group.len() < 2 && !touches_dropped {
            continue;
        }
        let (keeper, corners) = joined_face(cage, &group, &dropped)?;
        for &face in &group {
            let id = topology.face_id(FaceIndex::from_at(face));
            if id != keeper {
                builder.remove_face(id);
            }
        }
        builder.replace_face(keeper, &corners);
        joined.push(keeper);
    }
    let selection = Elements {
        faces: joined,
        ..Elements::default()
    };
    tidied(builder.finish(), selection)
}

/// The face the faces of a group become: the face with the smallest number, and the boundary of the group as its
/// corners, without the dissolved vertices.
///
/// # Parameters
/// - `cage`: the cage.
/// - `group`: the dense indices of the faces that are joined.
/// - `dropped`: the dissolved vertices, which the joined face does not visit.
///
/// # Errors
/// [`CageError::WouldPinch`] and [`CageError::FaceTooManyCorners`] as for [`run`].
fn joined_face(
    cage: &Cage,
    group: &[usize],
    dropped: &BTreeSet<VertexIndex>,
) -> Result<(CageFaceId, Vec<CageVertexId>), CageError> {
    let topology = cage.topology();
    let mut faces: Vec<FaceIndex> = group.iter().map(|&f| FaceIndex::from_at(f)).collect();
    faces.sort_by_key(|&f| cage.face(topology.face_id(f)).number());
    let in_group: BTreeSet<FaceIndex> = faces.iter().copied().collect();
    let vertex_id = |v: VertexIndex| topology.vertex_id(v);

    // The sides of the group that no face of the group continues across: at most one per vertex.
    let mut leaving: BTreeMap<VertexIndex, HalfEdgeIndex> = BTreeMap::new();
    let mut start = None;
    for &face in &faces {
        for half in topology.face_half_edges(face) {
            let inside = topology
                .twin(half)
                .is_some_and(|twin| in_group.contains(&topology.face(twin)));
            if inside {
                continue;
            }
            if leaving.insert(topology.origin(half), half).is_some() {
                return Err(CageError::WouldPinch(vertex_id(topology.origin(half))));
            }
            start.get_or_insert(half);
        }
    }
    let keeper = topology.face_id(faces[0]);
    let Some(start) = start else {
        return Err(CageError::WouldPinch(vertex_id(
            topology.face_vertices(faces[0]).next().expect("a face has corners"),
        )));
    };
    let mut cycle: Vec<VertexIndex> = Vec::new();
    let mut half = start;
    loop {
        cycle.push(topology.origin(half));
        match leaving.get(&topology.target(half)) {
            Some(&next) => half = next,
            None => return Err(CageError::WouldPinch(vertex_id(topology.target(half)))),
        }
        if half == start {
            break;
        }
    }
    if cycle.len() != leaving.len() {
        // Another boundary of the group: the joined face would surround a hole.
        let visited: BTreeSet<VertexIndex> = cycle.iter().copied().collect();
        let other = leaving
            .keys()
            .find(|v| !visited.contains(v))
            .expect("a boundary is longer than the cycle walked");
        return Err(CageError::WouldPinch(vertex_id(*other)));
    }
    let corners: Vec<CageVertexId> = cycle
        .iter()
        .filter(|v| !dropped.contains(v))
        .map(|&v| vertex_id(v))
        .collect();
    if corners.len() < MIN_CORNERS {
        return Err(CageError::WouldPinch(vertex_id(cycle[0])));
    }
    if corners.len() > FACE_SIDES_MAX {
        return Err(CageError::FaceTooManyCorners(keeper));
    }
    Ok((keeper, corners))
}

/// The fewest corners a face has.
const MIN_CORNERS: usize = 3;
