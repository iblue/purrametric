//! Insert Point: an edge between two points on the boundary of one face.

use crate::builder::{Built, CageBuilder};
use crate::cage::{Cage, Element, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageVertexId, FaceIndex, VertexIndex};
use crate::ops::splits::EdgeSplits;
use crate::ops::{FACES_PER_DIRECTION_MAX, Outcome, edge_index, open_ratio, vertex_index};
use crate::source::GeometrySource;

/// The fewest points an Insert Point has: one segment joins two points.
const POINTS_MIN: usize = 2;

/// A point of the cage that Insert Point cuts between: a vertex, or a place on an edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CagePoint {
    /// A vertex of the cage.
    Vertex(CageVertexId),
    /// A point on an edge, which becomes a vertex of the cage.
    OnEdge {
        /// The edge.
        edge: CageEdgeId,
        /// Where the point lies, as a fraction of the edge strictly between 0 and 1, counted from the first vertex of the
        /// edge.
        ratio: f64,
    },
}

impl CagePoint {
    /// The element the point is, for errors: the vertex or the edge it lies on.
    fn element(self) -> Element {
        match self {
            CagePoint::Vertex(vertex) => Element::Vertex(vertex),
            CagePoint::OnEdge { edge, .. } => Element::Edge(edge),
        }
    }
}

/// The parameters of the tool Insert Point.
///
/// Every point that lies on an edge becomes a vertex there (the two halves of the edge keep its tag, and the faces on
/// both sides of it get the vertex as a corner). Every two consecutive points are then joined by a new smooth edge that
/// splits a face in which they are corners that are not neighbours; a face may be cut several times.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. The position of a vertex it makes is that of a
/// vertex it names or a point between named vertices, so nothing is displaced.
#[derive(Clone, Debug, PartialEq)]
pub struct InsertPointParameters {
    /// The points in order: at least two, at most
    /// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX).
    pub points: Vec<CagePoint>,
}

/// Runs the tool Insert Point.
///
/// The new vertices are numbered in the order of the points. A cut between two points splits the face that has both as
/// corners that are not neighbours, the one with the smaller number if there are several; the part of the face that
/// contains its first corner keeps the face's handle and number, the other part is a new face. The new edges, which are
/// left selected, are smooth. The segments are cut in the order of the points, each in the cage the cuts before it left.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the points.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::CountOutOfRange`] with [`Parameter::Points`] for fewer than two points or more than
/// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX), [`CageError::UnknownElement`] for a vertex or an edge the cage
/// does not hold, [`CageError::NotFinite`] or [`CageError::RatioOutOfRange`] with [`Parameter::Ratio`] for a ratio that is
/// not strictly between 0 and 1, [`CageError::RepeatedPoint`] for a vertex followed by itself, [`CageError::SameEdge`]
/// naming the edge for two consecutive points on one edge (two points on it, or a vertex that is an end of the edge it
/// is joined to, or two vertices that an edge joins), [`CageError::NoCommonFace`] for two consecutive points that are
/// not corners of one face apart from each other, [`CageError::FaceTooManyCorners`] for a face that would get more than
/// the most corners, and the violations of [`Cage::check`] a result can have.
///
/// # Cost
/// O(points · size of the cage) for the index of the cage after each cut.
pub(crate) fn run(
    cage: &Cage,
    parameters: &InsertPointParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let points = &parameters.points;
    if points.len() < POINTS_MIN || points.len() > FACES_PER_DIRECTION_MAX as usize {
        return Err(CageError::CountOutOfRange(Parameter::Points));
    }
    let topology = cage.topology();
    for point in points {
        match *point {
            CagePoint::Vertex(vertex) => {
                vertex_index(cage, vertex)?;
            }
            CagePoint::OnEdge { edge, ratio } => {
                edge_index(cage, edge)?;
                open_ratio(ratio, Parameter::Ratio)?;
            }
        }
    }
    for pair in points.windows(2) {
        if let Some(edge) = joining_edge(cage, pair[0], pair[1])? {
            return Err(CageError::SameEdge(edge));
        }
    }

    // The points that lie on edges become vertices.
    let mut builder = CageBuilder::new(cage);
    let mut splits = EdgeSplits::new();
    let vertices: Vec<CageVertexId> = points
        .iter()
        .map(|&point| match point {
            CagePoint::Vertex(vertex) => vertex,
            CagePoint::OnEdge { edge, ratio } => {
                let index = edge_index(cage, edge).expect("the edge was checked");
                let first = cage.edge(edge).vertices()[0];
                let [origin, _] = topology.edge_ends(index);
                // The ratio is counted from the first vertex of the edge, the splits from the origin of its first
                // half-edge.
                let parameter = if topology.vertex_id(origin) == first {
                    ratio
                } else {
                    1.0 - ratio
                };
                let vertex = builder.add_vertex(EdgeSplits::point_on_edge(cage, index, parameter));
                splits.insert(index, parameter, vertex);
                vertex
            }
        })
        .collect();
    splits.insert_into_faces(cage, &mut builder, &Default::default())?;
    splits.tag_pieces(cage, &mut builder, |tag| tag);
    let Built {
        cage: mut current,
        mut created,
    } = builder.finish();

    // Every two consecutive points are joined across a face.
    let mut cuts = Vec::with_capacity(points.len() - 1);
    for (k, pair) in vertices.windows(2).enumerate() {
        let topology = current.topology();
        let (u, v) = (
            topology.vertex_index(pair[0]).expect("a point is a vertex of the cage"),
            topology.vertex_index(pair[1]).expect("a point is a vertex of the cage"),
        );
        let Some((face, corners)) = common_face(&current, u, v) else {
            return Err(CageError::NoCommonFace([points[k].element(), points[k + 1].element()]));
        };
        let (at_u, at_v) = (
            corners
                .iter()
                .position(|&c| c == pair[0])
                .expect("a corner of the face"),
            corners
                .iter()
                .position(|&c| c == pair[1])
                .expect("a corner of the face"),
        );
        let (low, high) = (at_u.min(at_v), at_u.max(at_v));
        let inner: Vec<CageVertexId> = corners[low..=high].to_vec();
        let outer: Vec<CageVertexId> = corners[high..].iter().chain(&corners[..=low]).copied().collect();
        let mut step = CageBuilder::new(&current);
        step.replace_face(topology.face_id(face), &outer);
        step.add_face(&inner);
        cuts.push(
            step.edge_between(pair[0], pair[1])
                .expect("the cut joins the two points"),
        );
        let built = step.finish();
        created.edges.extend(built.created.edges);
        created.faces.extend(built.created.faces);
        current = built.cage;
    }
    created.vertices.retain(|&v| current.try_vertex(v).is_some());
    created.edges.retain(|&e| current.try_edge(e).is_some());
    created.faces.retain(|&f| current.try_face(f).is_some());
    let selection = Elements {
        edges: cuts,
        ..Elements::default()
    };
    Outcome::checked(Built { cage: current, created }, selection)
}

/// The edge a pair of consecutive points lie on together, if they do: the cut between them would run along it.
///
/// # Errors
/// [`CageError::RepeatedPoint`] for a vertex followed by itself.
fn joining_edge(cage: &Cage, first: CagePoint, second: CagePoint) -> Result<Option<CageEdgeId>, CageError> {
    let topology = cage.topology();
    let ends = |edge: CageEdgeId| {
        let index = edge_index(cage, edge).expect("the edge was checked");
        topology.edge_ends(index).map(|end| topology.vertex_id(end))
    };
    Ok(match (first, second) {
        (CagePoint::Vertex(a), CagePoint::Vertex(b)) => {
            if a == b {
                return Err(CageError::RepeatedPoint(Element::Vertex(a)));
            }
            let (ia, ib) = (
                vertex_index(cage, a).expect("the vertex was checked"),
                vertex_index(cage, b).expect("the vertex was checked"),
            );
            topology
                .vertex_edges(ia)
                .into_iter()
                .find(|&e| topology.other_end(e, ia) == ib)
                .map(|e| topology.edge_id(e))
        }
        (CagePoint::OnEdge { edge: a, .. }, CagePoint::OnEdge { edge: b, .. }) => (a == b).then_some(a),
        (CagePoint::Vertex(vertex), CagePoint::OnEdge { edge, .. })
        | (CagePoint::OnEdge { edge, .. }, CagePoint::Vertex(vertex)) => ends(edge).contains(&vertex).then_some(edge),
    })
}

/// The face with the smallest number that has both vertices as corners that are not neighbours, and its corners.
fn common_face(cage: &Cage, u: VertexIndex, v: VertexIndex) -> Option<(FaceIndex, Vec<CageVertexId>)> {
    let topology = cage.topology();
    let mut best: Option<(u32, FaceIndex)> = None;
    for face in topology.vertex_faces(u) {
        let corners: Vec<VertexIndex> = topology.face_vertices(face).collect();
        let (Some(at_u), Some(at_v)) = (
            corners.iter().position(|&c| c == u),
            corners.iter().position(|&c| c == v),
        ) else {
            continue;
        };
        let n = corners.len();
        let apart = (at_v + n - at_u) % n;
        // The corners are neighbours if one step brings one to the other.
        if apart < 2 || apart > n - 2 {
            continue;
        }
        let number = cage.face(topology.face_id(face)).number();
        if best.is_none_or(|(smallest, _)| number < smallest) {
            best = Some((number, face));
        }
    }
    best.map(|(_, face)| {
        (
            face,
            topology.face_vertices(face).map(|c| topology.vertex_id(c)).collect(),
        )
    })
}

#[cfg(test)]
#[path = "insert_point_tests.rs"]
mod tests;
