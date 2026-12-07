//! The topological rules the tools share: splitting a vertex whose faces fall into several fans, merging vertices
//! together with the removal of what the merge leaves behind, and removing a vertex with two edges inside the surface.
//!
//! Each rule is a method of [`CageBuilder`]: it changes the cage under construction and keeps the identity of every
//! element that survives (its handle, its number, its tags). None of them checks the invariants of the result; the
//! operation that uses them calls [`Cage::check`](crate::Cage::check) and reports a violation as its own failure
//! ([`CageError::into_failure`](crate::CageError::into_failure)).

use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::DisjointSets;

use super::{CageBuilder, key};
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId};

/// The fewest distinct vertices a face has: a face with fewer is no face and goes.
const DISTINCT_CORNERS_MIN: usize = 3;

impl CageBuilder {
    /// Splits every given vertex whose faces fall into several fans: the vertex is replaced by one vertex per fan.
    ///
    /// The faces around a vertex are grouped into fans, two faces being in one fan if they share a side at the vertex
    /// that is not cut. The fan with the face of the smallest number keeps the vertex; every other fan gets a new
    /// vertex at the same position with the same corner and frozen tags, and its faces take the new vertex as a
    /// corner. The edges that two fans share (the cut) get a new edge beside the old one for the moved fan, with the
    /// sharpness of the edge they replace, so a crease stays a crease on both sides of a cut. An edge all of whose faces move with a fan
    /// moves with them and keeps its handle, its number and its tag. A vertex with one fan is not touched.
    ///
    /// # Parameters
    /// - `vertices`: the vertices to examine, in any order, repeats allowed; each is examined once, in ascending order
    ///   of its handle.
    /// - `cut`: edges that separate the faces on their two sides even though they share the edge: a cut along them.
    ///
    /// # Returns
    /// The pairs (old vertex, new vertex), in the order the new vertices were created.
    ///
    /// # Preconditions
    /// The builder holds the vertices and the edges; every face has distinct corners.
    ///
    /// # Cost
    /// O(corners) to find the faces around the vertices, then per examined vertex O(valence²) and per moved face the
    /// builder's cost of replacing a face.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// // Two triangles that meet at one vertex only: the cage violates the invariants (one vertex, two fans), and
    /// // the rule gives each triangle a vertex of its own.
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let [m, a, b, c, d] = [Vec3::ZERO, Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&[m, a, b]);
    /// builder.add_face(&[m, c, d]);
    /// let split = builder.split_vertices(&[m], &[]);
    /// assert_eq!(split.len(), 1);
    /// let cage = builder.finish().cage;
    /// assert_eq!((cage.vertex_count(), cage.check()), (6, Ok(())));
    /// ```
    pub fn split_vertices(
        &mut self,
        vertices: &[CageVertexId],
        cut: &[CageEdgeId],
    ) -> Vec<(CageVertexId, CageVertexId)> {
        let cut: BTreeSet<[CageVertexId; 2]> = cut
            .iter()
            .map(|&edge| {
                let [a, b] = self.cage.edge(edge).vertices;
                key(a, b)
            })
            .collect();
        let wanted: BTreeSet<CageVertexId> = vertices.iter().copied().collect();
        let around = self.faces_around(Some(&wanted));
        let mut created = Vec::new();
        for (&vertex, faces) in &around {
            // The neighbours of the vertex in each face, before any fan moves to a vertex of its own.
            let sides: BTreeMap<CageFaceId, [CageVertexId; 2]> = faces
                .iter()
                .map(|&face| (face, self.neighbours_at(face, vertex)))
                .collect();
            let fans = self.fans(vertex, faces, &sides, &cut);
            let keeper = (0..fans.len())
                .min_by_key(|&k| fans[k].iter().map(|&face| self.cage.face(face).number()).min())
                .expect("a vertex of a face has a fan");
            for (k, fan) in fans.iter().enumerate() {
                if k == keeper {
                    continue;
                }
                let original = self.cage.vertex(vertex);
                let (position, corner, frozen) = (original.position(), original.is_corner(), original.is_frozen());
                let copy = self.add_vertex(position);
                self.set_corner(copy, corner);
                self.set_frozen(copy, frozen);
                let neighbours: BTreeSet<CageVertexId> = fan.iter().flat_map(|face| sides[face]).collect();
                // An edge whose faces all move with the fan moves with them; an edge the fan shares with the others
                // (a cut) stays, and the fan gets an edge of its own beside it, with the same tag.
                let staying: BTreeSet<CageVertexId> = faces
                    .iter()
                    .filter(|face| !fan.contains(face))
                    .flat_map(|face| sides[face])
                    .collect();
                for &neighbour in neighbours.difference(&staying) {
                    self.move_edge_end(vertex, neighbour, copy);
                }
                for &face in fan {
                    let corners: Vec<CageVertexId> = self
                        .cage
                        .face(face)
                        .corners()
                        .iter()
                        .map(|&c| if c == vertex { copy } else { c })
                        .collect();
                    self.replace_face(face, &corners);
                }
                for &neighbour in neighbours.intersection(&staying) {
                    if let (Some(old), Some(new)) =
                        (self.edge_between(vertex, neighbour), self.edge_between(copy, neighbour))
                    {
                        let sharpness = self.cage.edge(old).sharpness;
                        self.set_sharpness(new, sharpness);
                    }
                }
                created.push((vertex, copy));
            }
        }
        created
    }

    /// Welds vertices: every vertex that is a key of `map` is replaced by its image, and what the weld leaves behind
    /// is removed.
    ///
    /// The faces take the images as corners. A face with fewer than three distinct vertices left is removed. An edge
    /// whose two ends become one vertex is removed. An edge keeps its handle and number when its ends are replaced;
    /// two edges between the same two vertices become one, the one with the smaller number, with the sharper of their
    /// tags, and the faces of both are its faces. A vertex replaced by another is removed with its edges when the
    /// builder is finished; the image keeps its own position and tags (the caller sets them).
    ///
    /// The result may violate the invariants, for instance if the merged edge gets three faces, the faces around an
    /// image fall into two fans, or a face visits an image twice; the caller checks.
    ///
    /// # Parameters
    /// - `map`: for every vertex to weld its image, the vertex it becomes.
    ///
    /// # Preconditions
    /// The builder holds every key and image; no image is a key (the map is applied once, not repeatedly).
    ///
    /// # Cost
    /// O(edges log edges + corners) for every call, whatever the size of the map.
    ///
    /// # Examples
    /// ```
    /// use std::collections::BTreeMap;
    ///
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// // Two triangles a b c and b d c on the common side b c. Welding d into a turns the second triangle into
    /// // b a c, the first one reversed: the two faces are the front and the back of one triangle.
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let [a, b, c, d] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(1.0, 1.0, 0.0)].map(|p| builder.add_vertex(p));
    /// builder.add_face(&[a, b, c]);
    /// builder.add_face(&[b, d, c]);
    /// builder.merge_vertices(&BTreeMap::from([(d, a)]));
    /// let cage = builder.finish().cage;
    /// assert_eq!((cage.vertex_count(), cage.edge_count(), cage.face_count()), (3, 3, 2));
    /// assert_eq!(cage.check(), Ok(()));
    /// ```
    pub fn merge_vertices(&mut self, map: &BTreeMap<CageVertexId, CageVertexId>) {
        for (&from, &to) in map {
            assert!(
                self.cage.try_vertex(from).is_some() && self.cage.try_vertex(to).is_some(),
                "a weld joins vertices of the cage, got {from:?} to {to:?}"
            );
            assert!(
                !map.contains_key(&to),
                "the image {to:?} of a weld is itself welded: the map is applied once"
            );
        }
        let image = |vertex: CageVertexId| map.get(&vertex).copied().unwrap_or(vertex);
        self.merge_edges(&image);
        let faces: Vec<CageFaceId> = self
            .cage
            .faces()
            .filter(|(_, face)| face.corners().iter().any(|corner| map.contains_key(corner)))
            .map(|(id, _)| id)
            .collect();
        for face in faces {
            let mut corners: Vec<CageVertexId> = Vec::new();
            for &corner in self.cage.face(face).corners() {
                let corner = image(corner);
                if corners.last() != Some(&corner) {
                    corners.push(corner);
                }
            }
            while corners.len() > 1 && corners.first() == corners.last() {
                corners.pop();
            }
            let distinct: BTreeSet<CageVertexId> = corners.iter().copied().collect();
            if distinct.len() < DISTINCT_CORNERS_MIN {
                self.remove_face(face);
            } else {
                self.replace_face(face, &corners);
            }
        }
        self.leftovers = true;
    }

    /// Removes every vertex that has exactly two edges inside the surface: the vertex goes, and its two edges become
    /// one. Repeats until no such vertex is left, because removing one can leave another.
    ///
    /// A vertex has two edges inside the surface if exactly two faces have it as a corner, both between the same two
    /// neighbours, running through it in opposite directions. The edge with the smaller number of the two stays, from
    /// its far end to the far end of the other, with the sharper of the two tags; the vertex is welded to the far end
    /// of the other ([`CageBuilder::merge_vertices`]). A vertex on the boundary is never removed, nor is one with more
    /// edges.
    ///
    /// # Returns
    /// The removed vertices in ascending order of their handles.
    ///
    /// # Cost
    /// O(corners + edges log edges) per round; a round removes every such vertex that no other one of the round
    /// touches, so the rounds are as many as the longest chain of neighbouring two-edged vertices, usually one or two.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageBuilder, CageOp, NoGeometry, Placement};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cube = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    ///
    /// // A vertex in the middle of an edge: the two faces of the edge become pentagons.
    /// let (edge, _) = cube.edges().next().expect("an edge");
    /// let [a, b] = cube.edge(edge).vertices();
    /// let mut builder = CageBuilder::new(&cube);
    /// let middle = (cube.vertex(a).position() + cube.vertex(b).position()) * 0.5;
    /// let m = builder.add_vertex(middle);
    /// for (id, face) in cube.faces() {
    ///     let corners = face.corners();
    ///     for k in 0..corners.len() {
    ///         let (from, to) = (corners[k], corners[(k + 1) % corners.len()]);
    ///         if (from, to) == (a, b) || (from, to) == (b, a) {
    ///             let mut with_middle = corners.to_vec();
    ///             with_middle.insert(k + 1, m);
    ///             builder.replace_face(id, &with_middle);
    ///         }
    ///     }
    /// }
    ///
    /// // The vertex has two edges inside the surface: it goes, and its two edges become the edge it sat on.
    /// assert_eq!(builder.remove_two_valent_vertices(), vec![m]);
    /// let cage = builder.finish().cage;
    /// assert_eq!((cage.vertex_count(), cage.edge_count(), cage.face_count()), (8, 12, 6));
    /// assert_eq!(cage.check(), Ok(()));
    /// ```
    pub fn remove_two_valent_vertices(&mut self) -> Vec<CageVertexId> {
        let mut removed = Vec::new();
        loop {
            let around = self.faces_around(None);
            let mut touched: BTreeSet<CageVertexId> = BTreeSet::new();
            let mut map: BTreeMap<CageVertexId, CageVertexId> = BTreeMap::new();
            for (&vertex, faces) in &around {
                let Some([near, far]) = self.two_valent_neighbours(vertex, faces) else {
                    continue;
                };
                if [vertex, near, far].iter().any(|v| touched.contains(v)) {
                    continue;
                }
                let (Some(to_near), Some(to_far)) = (self.edge_between(vertex, near), self.edge_between(vertex, far))
                else {
                    continue;
                };
                // The edge with the smaller number stays; the vertex is welded to the end of the other one.
                let near_stays = self.cage.edge(to_near).number() < self.cage.edge(to_far).number();
                let (kept, welded) = if near_stays { (to_near, far) } else { (to_far, near) };
                let sharper = self
                    .cage
                    .edge(to_near)
                    .sharpness
                    .sharper(self.cage.edge(to_far).sharpness);
                self.set_sharpness(kept, sharper);
                touched.extend([vertex, near, far]);
                map.insert(vertex, welded);
                removed.push(vertex);
            }
            if map.is_empty() {
                break;
            }
            self.merge_vertices(&map);
        }
        removed.sort();
        removed
    }

    /// Gives the edge between `from` and `neighbour` the vertex `to` as its end instead of `from`; it keeps its handle,
    /// its number and its tag.
    ///
    /// # Preconditions
    /// The builder has the edge between the two vertices and no edge between `to` and `neighbour`.
    fn move_edge_end(&mut self, from: CageVertexId, neighbour: CageVertexId, to: CageVertexId) {
        let edge = self
            .edge_between(from, neighbour)
            .expect("a side of a face has an edge");
        let ends = &mut self.cage.edges.get_mut(edge).vertices;
        for end in ends.iter_mut() {
            if *end == from {
                *end = to;
            }
        }
        self.index().remove(&key(from, neighbour));
        self.index().insert(key(to, neighbour), edge);
        self.cage.invalidate_topology();
    }

    /// The faces of the cage so far that have a vertex as a corner, per vertex, in ascending order of their handles.
    ///
    /// # Parameters
    /// - `only`: the vertices to collect for, or all vertices.
    fn faces_around(&self, only: Option<&BTreeSet<CageVertexId>>) -> BTreeMap<CageVertexId, Vec<CageFaceId>> {
        let mut around: BTreeMap<CageVertexId, Vec<CageFaceId>> = BTreeMap::new();
        for (id, face) in self.cage.faces() {
            for &corner in face.corners() {
                if only.is_none_or(|wanted| wanted.contains(&corner)) {
                    around.entry(corner).or_default().push(id);
                }
            }
        }
        around
    }

    /// The faces around `vertex` grouped into fans: two faces are in one fan if they share a side at the vertex that is
    /// not in `cut`. `sides` holds the neighbours of the vertex in each of the faces.
    fn fans(
        &self,
        vertex: CageVertexId,
        faces: &[CageFaceId],
        sides: &BTreeMap<CageFaceId, [CageVertexId; 2]>,
        cut: &BTreeSet<[CageVertexId; 2]>,
    ) -> Vec<Vec<CageFaceId>> {
        let sides: Vec<[CageVertexId; 2]> = faces.iter().map(|face| sides[face]).collect();
        let mut sets = DisjointSets::new(faces.len());
        for i in 0..faces.len() {
            for j in (i + 1)..faces.len() {
                let shared = sides[i]
                    .iter()
                    .any(|neighbour| sides[j].contains(neighbour) && !cut.contains(&key(vertex, *neighbour)));
                if shared {
                    sets.union(i, j);
                }
            }
        }
        sets.groups_of(faces)
    }

    /// The vertices before and after `vertex` in the corners of `face`.
    ///
    /// # Preconditions
    /// The face has the vertex as a corner.
    fn neighbours_at(&self, face: CageFaceId, vertex: CageVertexId) -> [CageVertexId; 2] {
        let corners = self.cage.face(face).corners();
        let at = corners
            .iter()
            .position(|&corner| corner == vertex)
            .expect("the face has the vertex as a corner");
        [
            corners[(at + corners.len() - 1) % corners.len()],
            corners[(at + 1) % corners.len()],
        ]
    }

    /// The two neighbours of a vertex that has exactly two edges inside the surface, the one before it in the first of
    /// its two faces first; empty for every other vertex.
    fn two_valent_neighbours(&self, vertex: CageVertexId, faces: &[CageFaceId]) -> Option<[CageVertexId; 2]> {
        let [first, second] = faces else {
            return None;
        };
        let [before, after] = self.neighbours_at(*first, vertex);
        let [other_before, other_after] = self.neighbours_at(*second, vertex);
        // The second face runs through the vertex the other way round, between the same two neighbours.
        (before != after && before == other_after && after == other_before).then_some([before, after])
    }

    /// Replaces the ends of every edge by their images: the edges whose ends become one vertex are removed, edges that
    /// become the same pair are one edge.
    fn merge_edges(&mut self, image: &dyn Fn(CageVertexId) -> CageVertexId) {
        let mut claimed: BTreeMap<[CageVertexId; 2], CageEdgeId> = BTreeMap::new();
        let mut removed: Vec<CageEdgeId> = Vec::new();
        let edges: Vec<CageEdgeId> = self.cage.edges().map(|(id, _)| id).collect();
        for id in edges {
            let [a, b] = self.cage.edge(id).vertices;
            let (a, b) = (image(a), image(b));
            if a == b {
                removed.push(id);
                continue;
            }
            let Some(&other) = claimed.get(&key(a, b)) else {
                claimed.insert(key(a, b), id);
                self.cage.edges.get_mut(id).vertices = [a, b];
                continue;
            };
            // Two edges between the same vertices: the smaller number stays, with the sharper tag.
            let (winner, loser) = if self.cage.edge(id).number < self.cage.edge(other).number {
                (id, other)
            } else {
                (other, id)
            };
            let sharpness = self
                .cage
                .edge(winner)
                .sharpness
                .sharper(self.cage.edge(loser).sharpness);
            let kept = self.cage.edges.get_mut(winner);
            kept.sharpness = sharpness;
            kept.vertices = [a, b];
            claimed.insert(key(a, b), winner);
            removed.push(loser);
        }
        for id in removed {
            let edge = self.cage.edges.remove(id);
            self.cage.numbers.edges.remove(&edge.number);
        }
        self.edge_index = None;
        self.cage.invalidate_topology();
    }
}
