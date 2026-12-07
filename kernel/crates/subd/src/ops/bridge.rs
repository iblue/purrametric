//! Bridge: faces between two boundary chains or two sets of faces.

use std::collections::BTreeSet;

use pm_numerics::{LINEAR_RESOLUTION, first_of_least};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Element, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageFaceId, CageVertexId, FaceIndex, VertexIndex};
use crate::ops::{Outcome, count, face_set, vertex_index};
use crate::source::GeometrySource;

/// One side of a Bridge.
#[derive(Clone, Debug, PartialEq)]
pub enum BridgeSide {
    /// A chain of boundary edges, given as its vertices in order, in either direction: at least two vertices, each joined
    /// to the next by a boundary edge, none twice. It is a loop if its last vertex is joined to its first by a boundary
    /// edge (the list holds every vertex of a boundary loop, and at least three), otherwise open.
    Chain(Vec<CageVertexId>),
    /// A set of faces, which the tool removes: the side is the loop that is the boundary of the region they make, which
    /// must be one loop of distinct vertices.
    Faces(Vec<CageFaceId>),
}

impl BridgeSide {
    /// The element that stands for the side in an error: its first vertex or face.
    fn anchor(&self) -> Option<Element> {
        match self {
            BridgeSide::Chain(vertices) => vertices.first().map(|&v| Element::Vertex(v)),
            BridgeSide::Faces(faces) => faces.first().map(|&f| Element::Face(f)),
        }
    }
}

/// The parameters of the tool Bridge.
///
/// Both sides are listed in the direction the faces beside them run along the boundary (a set of faces after its faces are
/// removed). The vertices of the first are paired with those of the second, the second taken against its direction, so
/// that the new faces run opposite to the faces beside each side, and the cage keeps its orientation. Between every two
/// paired vertices there are `segments` quads in a row; the rows between lie at equal fractions of the way from the first
/// vertex to the second.
///
/// Two loops are paired starting at the nearest pair of vertices (of those within the linear resolution of the nearest
/// distance, the first in the order of the numbers of the vertices of the first side, then of the second), moved on by the
/// twist. Two open chains are paired end to end: the first vertex of the first with the last of the second.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. What it builds or moves follows from the faces
/// and edges it works on and from distances measured in them, so it is the same on every image and no image can enter
/// the domain.
#[derive(Clone, Debug, PartialEq)]
pub struct BridgeParameters {
    /// The first side.
    pub first: BridgeSide,
    /// The second side.
    pub second: BridgeSide,
    /// The number of quads between paired vertices, 1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX).
    pub segments: u32,
    /// For loops: how many places further along the second loop (in the direction the faces beside it run) every vertex of
    /// the first is paired than with the nearest pair; any number, counted modulo the length of the loops. Open chains
    /// have no twist: it must be 0.
    pub twist: i32,
}

/// A side after it is resolved: its vertices in the direction the faces beside it run, and whether it is a loop.
struct Resolved {
    vertices: Vec<VertexIndex>,
    closed: bool,
    faces: Vec<FaceIndex>,
}

/// Resolves one side of a Bridge.
///
/// # Errors
/// [`CageError::EmptySelection`] for no vertex or face, [`CageError::UnknownElement`], [`CageError::BridgeKinds`] with
/// the anchors of both sides for a chain that is no chain of boundary edges or has a vertex twice or fewer than two
/// vertices, and for a set of faces whose boundary is not one loop of distinct vertices.
fn resolve(cage: &Cage, side: &BridgeSide, anchors: [Element; 2]) -> Result<Resolved, CageError> {
    let topology = cage.topology();
    let kinds = CageError::BridgeKinds(anchors);
    match side {
        BridgeSide::Chain(vertices) => {
            let mut indices = vertices
                .iter()
                .map(|&v| vertex_index(cage, v))
                .collect::<Result<Vec<_>, _>>()?;
            let distinct: BTreeSet<_> = indices.iter().copied().collect();
            if indices.len() < 2 || distinct.len() != indices.len() {
                return Err(kinds);
            }
            topology.boundary_path(&indices).map_err(|_| kinds)?;
            let closed = indices.len() >= 3
                && topology
                    .boundary_path(&[indices[indices.len() - 1], indices[0]])
                    .is_ok();
            // The faces beside the chain run from the first vertex to the second, or the other way.
            let along = topology.half_edge_between(indices[0], indices[1]).is_some();
            if !along {
                indices.reverse();
            }
            Ok(Resolved {
                vertices: indices,
                closed,
                faces: Vec::new(),
            })
        }
        BridgeSide::Faces(faces) => {
            let faces = face_set(cage, faces)?;
            let loops = topology.region_boundary(&faces);
            let [boundary] = &loops[..] else {
                return Err(kinds);
            };
            let distinct: BTreeSet<_> = boundary.vertices.iter().copied().collect();
            if distinct.len() != boundary.vertices.len() {
                return Err(kinds);
            }
            // The loop runs with the region on its left; after the region is removed the faces beside it run the other
            // way.
            let mut vertices = boundary.vertices.clone();
            vertices.reverse();
            Ok(Resolved {
                vertices,
                closed: true,
                faces,
            })
        }
    }
}

/// Runs the tool Bridge.
///
/// The new vertices of the rows between are numbered row by row, from the first side to the second, and along the side in
/// the order it is listed in. The new faces are numbered row by row likewise and left selected; the faces of the sets
/// are removed. Every new edge is smooth.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the two sides, the number of segments and the twist.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::CountOutOfRange`] with [`Parameter::Segments`] for a number of segments that is 0 or above
/// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX), and with [`Parameter::Twist`] for a twist of open chains,
/// [`CageError::EmptySelection`] and [`CageError::UnknownElement`] for a side without elements or with elements the cage
/// does not hold, [`CageError::BridgeKinds`] for sides that are not chains or loops of boundary edges, are not of one
/// kind (one a loop, the other open) or share a vertex, [`CageError::BridgeCounts`] for sides with different numbers of vertices, and the
/// violations of [`Cage::check`] a result can have (two sides whose quads would meet in an edge that already has two faces).
///
/// # Cost
/// O(vertices of the two sides · segments) and the nearest pair, O(n · m) for loops of n and m vertices.
pub(crate) fn run(
    cage: &Cage,
    parameters: &BridgeParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let segments = count(parameters.segments, Parameter::Segments)?;
    let (Some(first_anchor), Some(second_anchor)) = (parameters.first.anchor(), parameters.second.anchor()) else {
        return Err(CageError::EmptySelection);
    };
    let anchors = [first_anchor, second_anchor];
    let topology = cage.topology();
    let (first, second) = (
        resolve(cage, &parameters.first, anchors)?,
        resolve(cage, &parameters.second, anchors)?,
    );
    let shared = first.vertices.iter().any(|v| second.vertices.contains(v));
    if first.closed != second.closed || shared {
        return Err(CageError::BridgeKinds(anchors));
    }
    let n = first.vertices.len();
    if n != second.vertices.len() {
        return Err(CageError::BridgeCounts {
            first: n,
            second: second.vertices.len(),
        });
    }
    if !first.closed && parameters.twist != 0 {
        return Err(CageError::CountOutOfRange(Parameter::Twist));
    }

    // The vertices of the two sides in pairs: the first side from its first vertex (for loops from the nearest pair), the
    // second against its direction.
    let pairs: Vec<(VertexIndex, VertexIndex)> = if first.closed {
        let (start_a, start_b) = nearest_pair(cage, &first.vertices, &second.vertices);
        let length = n as i64;
        (0..n)
            .map(|k| {
                let ahead = (start_b as i64 - k as i64 + i64::from(parameters.twist)).rem_euclid(length) as usize;
                (first.vertices[(start_a + k) % n], second.vertices[ahead])
            })
            .collect()
    } else {
        (0..n)
            .map(|k| (first.vertices[k], second.vertices[n - 1 - k]))
            .collect()
    };

    let mut builder = CageBuilder::new(cage);
    let removed: BTreeSet<FaceIndex> = first.faces.iter().chain(&second.faces).copied().collect();
    for &face in &removed {
        builder.remove_face(topology.face_id(face));
    }
    // The rows of vertices from the first side to the second; those between are new, at equal fractions of the way.
    let mut rows: Vec<Vec<CageVertexId>> = vec![pairs.iter().map(|&(a, _)| topology.vertex_id(a)).collect()];
    for row in 1..segments {
        let fraction = row as f64 / segments as f64;
        let line = pairs
            .iter()
            .map(|&(a, b)| {
                let (from, to) = (cage.position_at(a), cage.position_at(b));
                builder.add_vertex(from + (to - from) * fraction)
            })
            .collect();
        rows.push(line);
    }
    rows.push(pairs.iter().map(|&(_, b)| topology.vertex_id(b)).collect());

    let quads = if first.closed { n } else { n - 1 };
    let mut selection = Elements::default();
    for row in 0..segments {
        for k in 0..quads {
            let next = (k + 1) % n;
            let corners = [rows[row][next], rows[row][k], rows[row + 1][k], rows[row + 1][next]];
            selection.faces.push(builder.add_face(&corners));
        }
    }
    Outcome::checked(builder.finish(), selection)
}

/// The pair of vertices, one from each list, that lie nearest to each other: of the pairs within the linear resolution of
/// the least distance, the first in the order of the numbers of the vertices of the first list, then of the second.
/// Returns their places in the lists.
fn nearest_pair(cage: &Cage, first: &[VertexIndex], second: &[VertexIndex]) -> (usize, usize) {
    let topology = cage.topology();
    let number = |v: VertexIndex| cage.vertex(topology.vertex_id(v)).number();
    let mut pairs: Vec<(usize, usize)> = (0..first.len())
        .flat_map(|a| (0..second.len()).map(move |b| (a, b)))
        .collect();
    pairs.sort_by_key(|&(a, b)| (number(first[a]), number(second[b])));
    let distances: Vec<f64> = pairs
        .iter()
        .map(|&(a, b)| cage.position_at(first[a]).dist(cage.position_at(second[b])))
        .collect();
    pairs[first_of_least(&distances, LINEAR_RESOLUTION)]
}

#[cfg(test)]
#[path = "bridge_tests.rs"]
mod tests;
