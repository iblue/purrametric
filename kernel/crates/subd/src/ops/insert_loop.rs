//! Insert Loop: new edge loops across a ring of edges.

use std::collections::BTreeSet;

use pm_numerics::smaller_exact;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageVertexId, FaceIndex};
use crate::ops::splits::EdgeSplits;
use crate::ops::{Outcome, count, edge_index, open_ratio};
use crate::source::GeometrySource;

/// The ratio of the middle of an edge: where the loops are centred when they are spaced equally.
const MIDDLE: f64 = 0.5;

/// How the new loops are spread over the ring.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LoopSpacing {
    /// The loops divide every edge of the ring into `count` + 1 equal parts: the same as [`LoopSpacing::Around`] the
    /// middle.
    Equal,
    /// The loops are spaced evenly about a ratio: they divide the stretch of the edge that is centred on the ratio and
    /// reaches as far as the nearer end into `count` + 1 equal parts. For one loop that is the ratio itself. The ratio is
    /// counted along every edge of the ring from the side of the first vertex of the picked edge, and lies strictly
    /// between 0 and 1.
    Around(f64),
}

/// The parameters of the tool Insert Loop.
///
/// Every quad of the ring through the edge is split between its two ring edges into `count` + 1 quads. The faces that
/// have a ring edge as a side without being in the ring (the face that ends an open ring: a face that is not a quad)
/// get the new vertices as corners.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. The new vertices lie on the edges of the ring, so
/// none lies outside the faces it works on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InsertLoopParameters {
    /// The edge the ring passes through.
    pub edge: CageEdgeId,
    /// The number of loops, 1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX).
    pub count: u32,
    /// Where the loops lie along the edges of the ring.
    pub spacing: LoopSpacing,
}

/// The ratios of `count` loops spread about `centre`: the stretch of the edge centred on `centre` that reaches as far as
/// the nearer end, in `count` + 1 equal parts.
fn loop_ratios(count: usize, centre: f64) -> Vec<f64> {
    let half = smaller_exact(
        centre,
        1.0 - centre,
        "both are distances to an end of the edge, computed from the same ratio",
    );
    let (start, width) = (centre - half, 2.0 * half);
    (1..=count)
        .map(|i| start + width * (i as f64 / (count + 1) as f64))
        .collect()
}

/// The first face that occurs twice in a list of faces.
fn first_repeated(faces: &[FaceIndex]) -> Option<FaceIndex> {
    let mut seen = BTreeSet::new();
    faces.iter().copied().find(|&face| !seen.insert(face))
}

/// Runs the tool Insert Loop.
///
/// The new vertices are numbered ring edge by ring edge, from the end of the ring that the walk reaches through the second
/// face of the picked edge, and along each edge from the side of the first vertex of the picked edge. The first of the
/// quads a ring quad is split into, the one at that side, keeps the number of the quad. The two halves of a split edge
/// keep its tag; the new edges across the ring are smooth. The new edges that run across the ring, one per ring quad and
/// loop, are left selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the edge, the number of loops and their spacing.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::UnknownElement`] for an edge the cage does not hold, [`CageError::CountOutOfRange`] with
/// [`Parameter::Loops`] for a number of loops that is 0 or above [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX),
/// [`CageError::NotFinite`] or [`CageError::RatioOutOfRange`] with [`Parameter::Ratio`] for a ratio that is not strictly
/// between 0 and 1, [`CageError::NoRing`] for an edge without a quad beside it, [`CageError::RingCrossesItself`] for a ring
/// that goes through a quad twice, and the violations of [`Cage::check`] a result can have (a face with too many
/// corners).
///
/// # Cost
/// O(ring · loops) with the builder's cost per element, and the check of the result.
pub(crate) fn run(
    cage: &Cage,
    parameters: &InsertLoopParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let loops = count(parameters.count, Parameter::Loops)?;
    let centre = match parameters.spacing {
        LoopSpacing::Equal => MIDDLE,
        LoopSpacing::Around(ratio) => open_ratio(ratio, Parameter::Ratio)?,
    };
    let topology = cage.topology();
    let edge = edge_index(cage, parameters.edge)?;
    let first = topology
        .vertex_index(cage.edge(parameters.edge).vertices()[0])
        .expect("an edge of the cage ends at vertices of the cage");
    let ring = topology.edge_ring(edge, first);
    if ring.quads.is_empty() {
        return Err(CageError::NoRing(parameters.edge));
    }
    if let Some(face) = first_repeated(&ring.quads) {
        return Err(CageError::RingCrossesItself(topology.face_id(face)));
    }
    let ratios = loop_ratios(loops, centre);

    let mut builder = CageBuilder::new(cage);
    let mut splits = EdgeSplits::new();
    // The new vertices on every ring edge, from the carried end.
    let mut rows: Vec<Vec<CageVertexId>> = Vec::with_capacity(ring.edges.len());
    for (k, &ring_edge) in ring.edges.iter().enumerate() {
        let [near, far] = ring.sides[k];
        let (a, b) = (cage.position_at(near), cage.position_at(far));
        let from_first_end = topology.edge_ends(ring_edge)[0] == near;
        let row: Vec<CageVertexId> = ratios
            .iter()
            .map(|&t| {
                let vertex = builder.add_vertex(a + (b - a) * t);
                splits.insert(ring_edge, if from_first_end { t } else { 1.0 - t }, vertex);
                vertex
            })
            .collect();
        rows.push(row);
    }

    let mut rebuilt = BTreeSet::new();
    for (k, &quad) in ring.quads.iter().enumerate() {
        let next = (k + 1) % ring.edges.len();
        let [p1, q1] = ring.sides[k];
        let [p2, q2] = ring.sides[next];
        let line = |p: crate::VertexIndex, row: &[CageVertexId], q: crate::VertexIndex| -> Vec<CageVertexId> {
            std::iter::once(topology.vertex_id(p))
                .chain(row.iter().copied())
                .chain(std::iter::once(topology.vertex_id(q)))
                .collect()
        };
        let (near, far) = (line(p1, &rows[k], q1), line(p2, &rows[next], q2));
        // The quad runs p1 → q1 → q2 → p2 if the face that has the side p1 → q1 is this one.
        let along = topology
            .half_edge_between(p1, q1)
            .is_some_and(|h| topology.face(h) == quad);
        let id = topology.face_id(quad);
        for j in 0..=loops {
            let corners = if along {
                [near[j], near[j + 1], far[j + 1], far[j]]
            } else {
                [near[j], far[j], far[j + 1], near[j + 1]]
            };
            if j == 0 {
                builder.replace_face(id, &corners);
            } else {
                builder.add_face(&corners);
            }
        }
        rebuilt.insert(quad);
    }
    splits.insert_into_faces(cage, &mut builder, &rebuilt)?;
    splits.tag_pieces(cage, &mut builder, |tag| tag);

    let mut selection = Elements::default();
    for k in 0..ring.quads.len() {
        let next = (k + 1) % ring.edges.len();
        for (&from, &to) in rows[k].iter().zip(&rows[next]) {
            let across = builder
                .edge_between(from, to)
                .expect("the quads of the ring join the new vertices of its edges");
            selection.edges.push(across);
        }
    }
    Outcome::checked(builder.finish(), selection)
}

#[cfg(test)]
#[path = "insert_loop_tests.rs"]
mod tests;

#[cfg(test)]
mod ratio_tests {
    use super::{first_repeated, loop_ratios};
    use crate::FaceIndex;

    #[test]
    fn loops_about_the_middle_divide_the_edge_equally() {
        for count in 1..6 {
            let ratios = loop_ratios(count, 0.5);
            let expected: Vec<f64> = (1..=count).map(|i| i as f64 / (count + 1) as f64).collect();
            assert_eq!(ratios, expected);
        }
    }

    #[test]
    fn loops_about_a_ratio_divide_the_stretch_to_the_nearer_end() {
        // One loop is at the ratio itself.
        for centre in [0.1, 0.25, 0.5, 0.8, 0.95] {
            assert!((loop_ratios(1, centre)[0] - centre).abs() < 1e-15);
        }
        // Two loops about a quarter: the stretch from 0 to a half in three parts.
        let ratios = loop_ratios(2, 0.25);
        assert!((ratios[0] - 1.0 / 6.0).abs() < 1e-15 && (ratios[1] - 1.0 / 3.0).abs() < 1e-15);
        // The other side is the mirror image.
        let mirrored = loop_ratios(2, 0.75);
        assert!((mirrored[0] - (1.0 - 1.0 / 3.0)).abs() < 1e-15 && (mirrored[1] - (1.0 - 1.0 / 6.0)).abs() < 1e-15);
        // They are inside the edge and ascending.
        for centre in [0.01, 0.3, 0.99] {
            let ratios = loop_ratios(5, centre);
            assert!(ratios.iter().all(|&t| t > 0.0 && t < 1.0));
            assert!(ratios.windows(2).all(|w| w[0] < w[1]));
        }
    }

    #[test]
    fn the_first_face_seen_twice_is_found() {
        let faces = [0, 3, 2, 3, 0].map(FaceIndex::from_at);
        assert_eq!(first_repeated(&faces), Some(FaceIndex::from_at(3)));
        assert_eq!(first_repeated(&faces[..3]), None);
        assert_eq!(first_repeated(&[]), None);
    }
}
