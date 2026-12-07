//! Vertices inserted into edges: what Insert Loop, Offset Edges, Insert Point and Subdivide share.
//!
//! A tool that cuts an edge puts new vertices into it. Every face beside the edge then has the new vertices among its
//! corners, in the order along its side, and the two halves of the edge keep its tag. [`EdgeSplits`] records the new
//! vertices per edge and does both.

use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::{Vec3, compare_exact};

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::error::CageError;
use crate::ids::{CageVertexId, EdgeIndex, FaceIndex};
use crate::sharpness::{FACE_SIDES_MAX, Sharpness};

/// The new vertices on the edges of a cage, each list in order along its edge from the first end of the edge (the origin
/// of its first half-edge in the topology of the cage).
///
/// Invariant: every list is in ascending order of the parameters its vertices were recorded with, which lie between 0
/// and 1 for the tools; vertices with the same parameter keep the order they were recorded in. Established by
/// [`EdgeSplits::insert`].
#[derive(Debug, Default)]
pub(crate) struct EdgeSplits {
    by_edge: BTreeMap<EdgeIndex, Vec<(f64, CageVertexId)>>,
}

impl EdgeSplits {
    /// No splits.
    pub(crate) fn new() -> EdgeSplits {
        EdgeSplits::default()
    }

    /// Records a new vertex on an edge.
    ///
    /// # Parameters
    /// - `edge`: the edge the vertex lies on.
    /// - `parameter`: where it lies, as the fraction of the edge from its first end.
    /// - `vertex`: the new vertex.
    pub(crate) fn insert(&mut self, edge: EdgeIndex, parameter: f64, vertex: CageVertexId) {
        let list = self.by_edge.entry(edge).or_default();
        // The parameters are chosen by the tool, not measured: their order is the order along the edge, and equal
        // ones keep the order they were recorded in.
        let at = list.partition_point(|&(other, _)| {
            compare_exact(
                other,
                parameter,
                "the parameters of the splits of an edge are chosen by the tool and their order is the order along the edge",
            )
            .is_le()
        });
        list.insert(at, (parameter, vertex));
    }

    /// The new vertices on an edge with their parameters, in order from the first end of the edge.
    pub(crate) fn on_edge(&self, edge: EdgeIndex) -> &[(f64, CageVertexId)] {
        self.by_edge.get(&edge).map_or(&[], Vec::as_slice)
    }

    /// The edges that have new vertices, in ascending order of their dense indices.
    pub(crate) fn edges(&self) -> impl Iterator<Item = EdgeIndex> + '_ {
        self.by_edge.keys().copied()
    }

    /// The faces that have a split edge as a side, in ascending order of their dense indices.
    pub(crate) fn faces(&self, cage: &Cage) -> BTreeSet<FaceIndex> {
        let topology = cage.topology();
        let mut faces = BTreeSet::new();
        for edge in self.edges() {
            let (first, second) = topology.edge_faces(edge);
            faces.insert(first);
            faces.extend(second);
        }
        faces
    }

    /// The corners of a face with the new vertices of its sides inserted, each run in the order the face passes along its
    /// side.
    ///
    /// # Parameters
    /// - `cage`: the cage the splits are of.
    /// - `face`: the dense index of the face.
    pub(crate) fn corners(&self, cage: &Cage, face: FaceIndex) -> Vec<CageVertexId> {
        let topology = cage.topology();
        let mut corners = Vec::with_capacity(topology.face_sides(face));
        for h in topology.face_half_edges(face) {
            corners.push(topology.vertex_id(topology.origin(h)));
            let edge = topology.edge(h);
            let splits = self.on_edge(edge);
            if topology.origin(h) == topology.edge_ends(edge)[0] {
                corners.extend(splits.iter().map(|&(_, vertex)| vertex));
            } else {
                corners.extend(splits.iter().rev().map(|&(_, vertex)| vertex));
            }
        }
        corners
    }

    /// Gives every face that has a split edge as a side, except those in `rebuilt`, the new vertices as corners.
    ///
    /// # Parameters
    /// - `cage`: the cage the splits are of.
    /// - `builder`: the builder to change the faces in.
    /// - `rebuilt`: the faces the tool has replaced itself, which already hold the new vertices.
    ///
    /// # Errors
    /// [`CageError::FaceTooManyCorners`] naming the first face (in ascending order) that would get more than
    /// [`FACE_SIDES_MAX`] corners; the builder is left as it was for that face and the faces after it.
    pub(crate) fn insert_into_faces(
        &self,
        cage: &Cage,
        builder: &mut CageBuilder,
        rebuilt: &BTreeSet<FaceIndex>,
    ) -> Result<(), CageError> {
        for face in self.faces(cage) {
            if rebuilt.contains(&face) {
                continue;
            }
            let id = cage.topology().face_id(face);
            let corners = self.corners(cage, face);
            if corners.len() > FACE_SIDES_MAX {
                return Err(CageError::FaceTooManyCorners(id));
            }
            builder.replace_face(id, &corners);
        }
        Ok(())
    }

    /// Gives every piece of a split edge a tag made from the tag of the edge.
    ///
    /// # Parameters
    /// - `cage`: the cage the splits are of.
    /// - `builder`: the builder to tag the pieces in; every face beside a split edge has been given the new vertices, so
    ///   that the pieces exist.
    /// - `inherit`: the tag a piece gets from the tag of its edge; the same tag for tools that cut an edge and keep the
    ///   surface it bounds, [`Sharpness::after_step`] for a refinement step.
    ///
    /// # Preconditions
    /// The faces beside every split edge are rebuilt ([`EdgeSplits::insert_into_faces`] or the tool's own).
    pub(crate) fn tag_pieces(&self, cage: &Cage, builder: &mut CageBuilder, inherit: fn(Sharpness) -> Sharpness) {
        let topology = cage.topology();
        for (&edge, splits) in &self.by_edge {
            let tag = inherit(cage.edge(topology.edge_id(edge)).sharpness());
            if tag == Sharpness::Smooth {
                continue;
            }
            let [first, last] = topology.edge_ends(edge).map(|end| topology.vertex_id(end));
            let chain: Vec<CageVertexId> = std::iter::once(first)
                .chain(splits.iter().map(|&(_, vertex)| vertex))
                .chain(std::iter::once(last))
                .collect();
            for pair in chain.windows(2) {
                let piece = builder
                    .edge_between(pair[0], pair[1])
                    .expect("the faces beside a split edge hold its new vertices, so the piece exists");
                builder.set_sharpness(piece, tag);
            }
        }
    }

    /// The point of an edge at a fraction of its length from its first end.
    ///
    /// # Parameters
    /// - `cage`: the cage the edge belongs to.
    /// - `edge`: the dense index of the edge.
    /// - `parameter`: the fraction from the first end.
    pub(crate) fn point_on_edge(cage: &Cage, edge: EdgeIndex, parameter: f64) -> Vec3 {
        let [first, last] = cage.topology().edge_ends(edge);
        let (a, b) = (cage.position_at(first), cage.position_at(last));
        a + (b - a) * parameter
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use pm_numerics::Vec3;

    use super::EdgeSplits;
    use crate::test_support::{grid, grid_edge, grid_vertex};
    use crate::{CageBuilder, FaceIndex, Sharpness};

    #[test]
    fn the_splits_of_an_edge_are_kept_in_order_along_it() {
        let cage = grid(1, 1, |_, _| 0.0);
        let edge = cage
            .topology()
            .edge_index(grid_edge(&cage, 1, (0, 0), (1, 0)))
            .expect("an edge");
        let mut builder = CageBuilder::new(&cage);
        let (a, b, c) = (
            builder.add_vertex(Vec3::ZERO),
            builder.add_vertex(Vec3::ZERO),
            builder.add_vertex(Vec3::ZERO),
        );
        let mut splits = EdgeSplits::new();
        splits.insert(edge, 0.7, a);
        splits.insert(edge, 0.2, b);
        splits.insert(edge, 0.2, c);
        let order: Vec<_> = splits.on_edge(edge).iter().map(|&(_, v)| v).collect();
        assert_eq!(
            order,
            vec![b, c, a],
            "ascending, equal parameters in the order recorded"
        );
        assert!(splits.on_edge(crate::EdgeIndex::from_at(3)).is_empty());
        assert_eq!(splits.edges().collect::<Vec<_>>(), vec![edge]);
    }

    #[test]
    fn a_face_takes_the_new_vertices_of_its_sides_in_the_direction_it_runs() {
        let cage = grid(2, 1, |_, _| 0.0);
        let topology = cage.topology();
        // The shared edge between the two quads, split twice. The first quad runs it upwards, the second downwards.
        let shared = topology
            .edge_index(grid_edge(&cage, 2, (1, 0), (1, 1)))
            .expect("an edge");
        let mut builder = CageBuilder::new(&cage);
        let low = builder.add_vertex(Vec3::new(1.0, 0.25, 0.0));
        let high = builder.add_vertex(Vec3::new(1.0, 0.75, 0.0));
        let mut splits = EdgeSplits::new();
        // The parameters are measured from the first end of the edge, whichever end that is.
        let first = topology.edge_ends(shared)[0];
        let from_bottom = cage.position_at(first).y == 0.0;
        let (p_low, p_high) = if from_bottom { (0.25, 0.75) } else { (0.75, 0.25) };
        splits.insert(shared, p_low, low);
        splits.insert(shared, p_high, high);
        let left = splits.corners(&cage, FaceIndex::from_at(0));
        let right = splits.corners(&cage, FaceIndex::from_at(1));
        assert_eq!(left.len(), 6);
        assert_eq!(right.len(), 6);
        // The left face runs up the shared side: low before high; the right face runs down it.
        let at = |corners: &[crate::CageVertexId], v| corners.iter().position(|&c| c == v).expect("a corner");
        assert!(at(&left, low) < at(&left, high));
        assert!(at(&right, high) < at(&right, low));
        let faces: BTreeSet<_> = splits.faces(&cage).into_iter().collect();
        assert_eq!(faces, BTreeSet::from([FaceIndex::from_at(0), FaceIndex::from_at(1)]));
        // A face without a split side keeps its corners.
        let other = grid(2, 2, |_, _| 0.0);
        assert_eq!(EdgeSplits::new().corners(&other, FaceIndex::from_at(0)).len(), 4);
    }

    #[test]
    fn inserting_into_faces_leaves_the_faces_the_tool_rebuilt_alone_and_the_pieces_keep_the_tag() {
        let cage = grid(2, 1, |_, _| 0.0);
        let shared_id = grid_edge(&cage, 2, (1, 0), (1, 1));
        let mut tags = CageBuilder::new(&cage);
        tags.set_sharpness(shared_id, Sharpness::Semi(2.0));
        let cage = tags.finish().cage;
        let topology = cage.topology();
        let shared = topology.edge_index(shared_id).expect("an edge");
        let mut builder = CageBuilder::new(&cage);
        let middle = builder.add_vertex(Vec3::new(1.0, 0.5, 0.0));
        let mut splits = EdgeSplits::new();
        splits.insert(shared, 0.5, middle);
        assert_eq!(EdgeSplits::point_on_edge(&cage, shared, 0.5), Vec3::new(1.0, 0.5, 0.0));
        splits
            .insert_into_faces(&cage, &mut builder, &BTreeSet::new())
            .expect("a face with six corners");
        splits.tag_pieces(&cage, &mut builder, |tag| tag);
        let (below, above) = (
            builder
                .edge_between(grid_vertex(&cage, 2, 1, 0), middle)
                .expect("a piece"),
            builder
                .edge_between(middle, grid_vertex(&cage, 2, 1, 1))
                .expect("a piece"),
        );
        let result = builder.finish().cage;
        assert_eq!(result.edge(below).sharpness(), Sharpness::Semi(2.0));
        assert_eq!(result.edge(above).sharpness(), Sharpness::Semi(2.0));
        assert_eq!(result.check(), Ok(()));
        assert!(result.try_edge(shared_id).is_none(), "the edge itself is gone");
        // Faces the tool has rebuilt itself are skipped.
        let mut builder = CageBuilder::new(&cage);
        let middle = builder.add_vertex(Vec3::new(1.0, 0.5, 0.0));
        let mut splits = EdgeSplits::new();
        splits.insert(shared, 0.5, middle);
        let skip = BTreeSet::from([FaceIndex::from_at(0), FaceIndex::from_at(1)]);
        splits
            .insert_into_faces(&cage, &mut builder, &skip)
            .expect("nothing to insert");
        assert_eq!(
            builder
                .cage()
                .face(cage.topology().face_id(FaceIndex::from_at(0)))
                .corners()
                .len(),
            4
        );
    }
}
