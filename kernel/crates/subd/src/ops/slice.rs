//! Slice: every face a plane crosses is cut along it, and one side is optionally deleted.

use std::collections::{BTreeMap, BTreeSet};

use pm_geometry::Plane;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, classify};

use crate::builder::{Built, CageBuilder};
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId, EdgeIndex, FaceIndex};
use crate::ops::Outcome;
use crate::ops::splits::EdgeSplits;
use crate::ops::support::checked;
use crate::source::GeometrySource;
use crate::symmetry::signed_distance;

/// Which side of the plane of a Slice stays.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SliceKeep {
    /// Both sides: the faces are cut and none is deleted.
    Both,
    /// The side the normal of the plane points to.
    Front,
    /// The side the normal of the plane points away from.
    Back,
}

/// The parameters of the tool Slice: every face the plane crosses is cut along it, and with one side kept the faces
/// strictly on the other side are deleted.
///
/// A vertex within the linear resolution of the plane is on it. An edge with its ends strictly on both sides gets a
/// vertex where it crosses the plane, and its two halves keep its tag. A face with corners on the plane that are not
/// neighbours is split between them, the corners on the plane taken pairwise in the order of the boundary of the face,
/// starting at its first corner. A face is strictly on the other side if it has a corner strictly on that side and
/// none strictly on the kept side; faces on the plane belong to neither side. Where the deletion separates the faces
/// around a vertex into several fans, the vertex is split, as by Delete.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It names no element and acts on every face; it
/// moves no vertex: a face is cut at the plane and a side is deleted, so an image is cut or deleted and none is moved
/// in.
#[derive(Clone, Debug, PartialEq)]
pub struct SliceParameters {
    /// The plane; its normal says which side is the front.
    pub plane: Plane,
    /// Which side stays.
    pub keep: SliceKeep,
}

/// Where a vertex lies relative to the plane of a Slice.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Side {
    Front,
    Back,
    On,
}

/// Runs the tool Slice. The elements on the plane are selected: the vertices on it, the edges with both ends on it
/// and the faces with all corners on it.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the plane and the side that stays.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::NotFinite`] with [`Parameter::Plane`] if the origin of the plane is not finite;
/// [`CageError::FaceTooManyCorners`] if a face would get more corners than a face may have;
/// [`CageError::NotManifold`] if a cut joins two corners that an edge joins already, so that the edge would get a
/// third face; the other violations of [`Cage::check`] under their own names. A frozen vertex that loses all its faces
/// makes [`Cage::apply`](crate::Cage::apply) fail with [`CageError::Frozen`].
///
/// # Cost
/// O(elements log elements).
pub(crate) fn run(
    cage: &Cage,
    parameters: &SliceParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    if !parameters.plane.frame().origin().is_finite() {
        return Err(CageError::NotFinite(Parameter::Plane));
    }
    slice_scoped(cage, None, &parameters.plane, parameters.keep)
}

/// Slices the faces of `scope` (all faces for `None`) at a plane.
///
/// The scope is a set of whole components: its vertices are used by its faces only. The elements the slice creates
/// are reported in `created`; the selection (the elements on the plane) is filled for the whole cage only.
///
/// # Parameters
/// - `cage`: the cage.
/// - `scope`: the faces to slice, whole components.
/// - `plane`: the plane.
/// - `keep`: the side that stays.
///
/// # Preconditions
/// The cage holds the faces of the scope and is valid.
///
/// # Errors
/// As [`run`].
pub(crate) fn slice_scoped(
    cage: &Cage,
    scope: Option<&BTreeSet<CageFaceId>>,
    plane: &Plane,
    keep: SliceKeep,
) -> Result<Outcome, CageError> {
    let topology = cage.topology();
    let faces: Vec<FaceIndex> = match scope {
        None => (0..topology.face_count()).map(FaceIndex::from_at).collect(),
        Some(set) => set
            .iter()
            .map(|&face| {
                topology
                    .face_index(face)
                    .expect("the cage holds the faces of the scope")
            })
            .collect(),
    };

    // The side of every vertex of the scope.
    let mut sides: BTreeMap<CageVertexId, (Side, f64)> = BTreeMap::new();
    let mut edges: BTreeSet<EdgeIndex> = BTreeSet::new();
    for &face in &faces {
        for half_edge in topology.face_half_edges(face) {
            edges.insert(topology.edge(half_edge));
            let vertex = topology.vertex_id(topology.origin(half_edge));
            sides.entry(vertex).or_insert_with(|| {
                let distance = signed_distance(plane, cage.vertex(vertex).position());
                let side = match classify(distance, LINEAR_RESOLUTION) {
                    Comparison::Greater => Side::Front,
                    Comparison::Less => Side::Back,
                    Comparison::Within => Side::On,
                };
                (side, distance)
            });
        }
    }

    // A vertex where every edge with its ends strictly on both sides crosses the plane.
    let mut builder = CageBuilder::new(cage);
    let mut splits = EdgeSplits::new();
    for &edge in &edges {
        let [first, last] = topology.edge_ends(edge).map(|end| topology.vertex_id(end));
        let ((side_first, d_first), (side_last, d_last)) = (sides[&first], sides[&last]);
        if matches!(
            (side_first, side_last),
            (Side::Front, Side::Back) | (Side::Back, Side::Front)
        ) {
            // The distances have opposite signs and each is beyond the resolution, so the ratio lies strictly
            // between 0 and 1.
            let ratio = d_first / (d_first - d_last);
            let vertex = builder.add_vertex(EdgeSplits::point_on_edge(cage, edge, ratio));
            splits.insert(edge, ratio, vertex);
            sides.insert(vertex, (Side::On, 0.0));
        }
    }
    splits.insert_into_faces(cage, &mut builder, &BTreeSet::new())?;
    splits.tag_pieces(cage, &mut builder, |tag| tag);
    let Built {
        cage: split,
        mut created,
    } = builder.finish();

    // Every face with corners on the plane that are not neighbours is cut between them, pairwise along its boundary.
    let scope_faces: Vec<CageFaceId> = faces.iter().map(|&face| topology.face_id(face)).collect();
    let mut builder = CageBuilder::new(&split);
    let mut dropped: BTreeSet<CageVertexId> = BTreeSet::new();
    for &face in &scope_faces {
        let corners = split.face(face).corners().to_vec();
        let polygons = cut_face(&corners, &sides);
        let keeps = |polygon: &[CageVertexId]| match keep {
            SliceKeep::Both => true,
            SliceKeep::Front => !strictly(polygon, &sides, Side::Back, Side::Front),
            SliceKeep::Back => !strictly(polygon, &sides, Side::Front, Side::Back),
        };
        // The last polygon keeps the face; the others are new faces.
        let (last, others) = polygons.split_last().expect("a face has at least itself");
        for polygon in others {
            if keeps(polygon) {
                builder.add_face(polygon);
            } else {
                dropped.extend(polygon.iter().copied());
            }
        }
        if !keeps(last) {
            builder.remove_face(face);
            dropped.extend(last.iter().copied());
        } else if last.len() != corners.len() {
            builder.replace_face(face, last);
        }
    }
    // The faces around a vertex of a deleted polygon may now be several fans.
    let touched: Vec<CageVertexId> = dropped.into_iter().collect();
    builder.split_vertices(&touched, &[]);
    let built = builder.finish();
    created.vertices.extend(built.created.vertices);
    created.edges.extend(built.created.edges);
    created.faces.extend(built.created.faces);

    let selection = if scope.is_none() {
        on_plane(&built.cage, plane)
    } else {
        Elements::default()
    };
    checked(
        Built {
            cage: built.cage,
            created,
        },
        selection,
    )
}

/// The polygons a face is cut into by the corners on the plane, in the order of the cuts; the last one keeps the face.
///
/// The corners on the plane are taken pairwise in the order of the boundary; a pair that is not a pair of neighbours
/// is cut: the polygon from one to the other becomes a polygon of its own, and the cut continues in the rest.
fn cut_face(corners: &[CageVertexId], sides: &BTreeMap<CageVertexId, (Side, f64)>) -> Vec<Vec<CageVertexId>> {
    let on: Vec<CageVertexId> = corners
        .iter()
        .copied()
        .filter(|corner| sides[corner].0 == Side::On)
        .collect();
    let mut polygons = Vec::new();
    let mut current = corners.to_vec();
    for &[first, second] in on.as_chunks::<2>().0 {
        let n = current.len();
        let at_u = current
            .iter()
            .position(|&c| c == first)
            .expect("a corner of the polygon");
        let at_v = current
            .iter()
            .position(|&c| c == second)
            .expect("a corner of the polygon");
        let (low, high) = (at_u.min(at_v), at_u.max(at_v));
        // Neighbours: one step along the boundary brings one to the other.
        if high - low < 2 || high - low > n - 2 {
            continue;
        }
        polygons.push(current[low..=high].to_vec());
        current = current[high..].iter().chain(&current[..=low]).copied().collect();
    }
    polygons.push(current);
    polygons
}

/// True if the polygon has a corner on side `beyond` and none on side `kept`.
fn strictly(polygon: &[CageVertexId], sides: &BTreeMap<CageVertexId, (Side, f64)>, beyond: Side, kept: Side) -> bool {
    polygon.iter().any(|corner| sides[corner].0 == beyond) && polygon.iter().all(|corner| sides[corner].0 != kept)
}

/// The elements of the cage on the plane: its vertices, the edges between two of them, the faces whose corners all are.
fn on_plane(cage: &Cage, plane: &Plane) -> Elements {
    let on = |vertex: CageVertexId| {
        classify(
            signed_distance(plane, cage.vertex(vertex).position()),
            LINEAR_RESOLUTION,
        ) == Comparison::Within
    };
    Elements {
        vertices: cage.vertices().map(|(id, _)| id).filter(|&id| on(id)).collect(),
        edges: cage
            .edges()
            .filter(|(_, edge)| edge.vertices().iter().all(|&end| on(end)))
            .map(|(id, _)| id)
            .collect::<Vec<CageEdgeId>>(),
        faces: cage
            .faces()
            .filter(|(_, face)| face.corners().iter().all(|&corner| on(corner)))
            .map(|(id, _)| id)
            .collect(),
    }
}
