//! The only way to build or change a cage: a builder that adds, removes and replaces elements, gives them numbers and
//! keeps the arenas and the number maps consistent.

use std::collections::BTreeMap;

use pm_arena::{Id, SmallList};
use pm_naming::Token;
use pm_numerics::Vec3;

use crate::cage::{Cage, CageEdge, CageFace, CageVertex, Elements};
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId};
use crate::sharpness::{FACE_SIDES_MAX, Sharpness};

mod rules;

/// What a builder returns: the cage and the elements that were created and still exist in it.
#[derive(Clone, Debug)]
pub struct Built {
    /// The cage.
    pub cage: Cage,
    /// The vertices, edges and faces the builder created, in the order of their creation, without those it removed
    /// again.
    pub created: Elements,
}

/// A cage under construction: a copy of a cage that is changed element by element.
///
/// The builder keeps the cage consistent as far as its own bookkeeping goes: every element has a number that is never
/// given twice, the number maps hold the live elements, adding a face creates the edges of its sides that do not exist
/// yet, and elements left without faces go when the builder is finished: an edge no face has as a side, and then a
/// vertex no edge ends at. It does not check the invariants of the cage, in particular not manifoldness or orientation;
/// whoever builds a cage that may violate them calls [`Cage::check`] on the result, as [`Cage::apply`] does.
///
/// Invariant: `cage` is the cage built so far; `edge_index`, once built, holds every edge of `cage` under its two ends
/// (the smaller id first); `created` lists ids of the arenas, ascending.
///
/// # Cost
/// A builder is a clone of the cage, O(1). The first face added or looked up builds the index of the edges by their
/// ends, O(edges log edges); after that every operation is O(log) plus the copy of the leaf it writes. Finishing after
/// faces were removed or replaced costs O(faces).
#[derive(Debug)]
pub struct CageBuilder {
    cage: Cage,
    edge_index: Option<BTreeMap<[CageVertexId; 2], CageEdgeId>>,
    created: Elements,
    leftovers: bool,
}

/// The key of an edge in the index: its ends, the smaller id first.
fn key(a: CageVertexId, b: CageVertexId) -> [CageVertexId; 2] {
    if a < b { [a, b] } else { [b, a] }
}

impl CageBuilder {
    /// A builder that starts from `cage`.
    ///
    /// # Parameters
    /// - `cage`: the cage to change; it stays as it is.
    pub fn new(cage: &Cage) -> CageBuilder {
        CageBuilder {
            cage: cage.clone(),
            edge_index: None,
            created: Elements::default(),
            leftovers: false,
        }
    }

    /// The cage as it is built so far, to read from; it may violate the invariants until the builder is finished.
    pub fn cage(&self) -> &Cage {
        &self.cage
    }

    /// Adds a vertex and gives it the next number of the vertices.
    ///
    /// # Parameters
    /// - `position`: where the vertex lies.
    ///
    /// # Returns
    /// The handle of the new vertex, which is neither a corner nor frozen and has no edge until a face uses it.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let a = builder.add_vertex(Vec3::X);
    /// let b = builder.add_vertex(Vec3::Y);
    /// // The numbers count up from 1 in the order of creation.
    /// assert_eq!((builder.cage().vertex(a).number(), builder.cage().vertex(b).number()), (1, 2));
    /// ```
    pub fn add_vertex(&mut self, position: Vec3) -> CageVertexId {
        let number = self.cage.numbers.counters.next(Token::CageVertex);
        let id = self.cage.vertices.insert(CageVertex {
            number,
            position,
            corner: false,
            frozen: false,
        });
        self.cage.numbers.vertices.set(number, id);
        self.cage.invalidate_topology();
        self.created.vertices.push(id);
        id
    }

    /// The edge between two vertices, if the cage has one.
    ///
    /// # Parameters
    /// - `a`: one end.
    /// - `b`: the other end.
    ///
    /// # Cost
    /// O(log edges), after the index of the edges is built on the first call.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let [a, b, c] = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&[a, b, c]);
    /// assert!(builder.edge_between(c, b).is_some(), "the side b c, found from either end");
    /// let d = builder.add_vertex(Vec3::Z);
    /// assert!(builder.edge_between(a, d).is_none());
    /// ```
    pub fn edge_between(&mut self, a: CageVertexId, b: CageVertexId) -> Option<CageEdgeId> {
        self.index().get(&key(a, b)).copied()
    }

    /// Adds a face with these vertices in order and gives it the next number of the faces. The edges of its sides that
    /// the cage does not have yet are created, in the order of the sides, and get the next numbers of the edges, as
    /// smooth edges from the vertex of the side to the next one.
    ///
    /// # Parameters
    /// - `corners`: the vertices of the face in the order of its boundary, counter-clockwise seen from the side its
    ///   normal points to.
    ///
    /// # Returns
    /// The handle of the new face.
    ///
    /// # Preconditions
    /// The corners are 3 to [`FACE_SIDES_MAX`] vertices of the cage; whether they are distinct is checked by
    /// [`Cage::check`], not here. A violation of the number of corners or a corner that is no vertex is a bug.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y].map(|p| builder.add_vertex(p));
    /// let face = builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// // A quad has four sides, and the builder made the four edges.
    /// assert_eq!((cage.face(face).corners().len(), cage.edge_count()), (4, 4));
    /// ```
    pub fn add_face(&mut self, corners: &[CageVertexId]) -> CageFaceId {
        self.ensure_edges(corners);
        let number = self.cage.numbers.counters.next(Token::CageFace);
        let id = self.cage.faces.insert(CageFace {
            number,
            corners: SmallList::from_slice(corners),
        });
        self.cage.numbers.faces.set(number, id);
        self.cage.invalidate_topology();
        self.created.faces.push(id);
        id
    }

    /// Adds a copy of every element of `source`, shifted by `offset`: its vertices with their corner and frozen tags,
    /// its faces with the corners in the same order, and its edges with their sharpness. The copies get the next
    /// numbers of their kinds, vertices and faces in the order of `source`, and the copy is a component of its own: it
    /// shares no vertex with what the builder held.
    ///
    /// The symmetries of `source` are not copied: they relate elements of `source` and say nothing of the copy.
    ///
    /// # Parameters
    /// - `source`: the cage to copy.
    /// - `offset`: the shift of every position.
    ///
    /// # Returns
    /// The handles of the copies of the vertices of `source`, in the order of [`Cage::vertices`].
    ///
    /// # Cost
    /// O((vertices + edges + faces) log edges) of `source`, the copies of the edges being found by their ends.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let square = builder.finish().cage;
    /// // Two squares side by side: two components of four vertices each.
    /// let mut builder = CageBuilder::new(&square);
    /// builder.add_copy(&square, Vec3::new(3.0, 0.0, 0.0));
    /// let cage = builder.finish().cage;
    /// assert_eq!((cage.vertex_count(), cage.edge_count(), cage.face_count()), (8, 8, 2));
    /// ```
    pub fn add_copy(&mut self, source: &Cage, offset: Vec3) -> Vec<CageVertexId> {
        let mut copies = BTreeMap::new();
        let ids: Vec<CageVertexId> = source
            .vertices()
            .map(|(id, vertex)| {
                let copy = self.add_vertex(vertex.position + offset);
                self.set_corner(copy, vertex.corner);
                self.set_frozen(copy, vertex.frozen);
                copies.insert(id, copy);
                copy
            })
            .collect();
        for (_, face) in source.faces() {
            let corners: Vec<CageVertexId> = face.corners().iter().map(|corner| copies[corner]).collect();
            self.add_face(&corners);
        }
        for (_, edge) in source.edges() {
            if !matches!(edge.sharpness, Sharpness::Smooth) {
                let [a, b] = edge.vertices();
                let copy = self
                    .edge_between(copies[&a], copies[&b])
                    .expect("a side of a copied face: the edge of the source has a copy");
                self.set_sharpness(copy, edge.sharpness);
            }
        }
        ids
    }

    /// Gives a face other corners, keeping its number and its handle. The edges of the new sides that do not exist
    /// are created; the edges of the old sides stay, and go at the end if no face has them as a side any more.
    ///
    /// # Parameters
    /// - `face`: the face.
    /// - `corners`: its new vertices in order, as for [`CageBuilder::add_face`].
    ///
    /// # Preconditions
    /// The builder holds the face; the corners as for [`CageBuilder::add_face`].
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let [a, b, c, d] = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y].map(|p| builder.add_vertex(p));
    /// let face = builder.add_face(&[a, b, c, d]);
    /// // The face gives up the corner d: it keeps its number, and d, left without an edge, goes.
    /// builder.replace_face(face, &[a, b, c]);
    /// let cage = builder.finish().cage;
    /// assert_eq!((cage.face(face).number(), cage.face(face).corners().len()), (1, 3));
    /// assert!(cage.try_vertex(d).is_none());
    /// ```
    pub fn replace_face(&mut self, face: CageFaceId, corners: &[CageVertexId]) {
        self.ensure_edges(corners);
        self.cage.faces.get_mut(face).corners = SmallList::from_slice(corners);
        self.cage.invalidate_topology();
        self.leftovers = true;
    }

    /// Removes a face. Its edges stay, and go at the end if no other face has them as a side; so do the vertices that
    /// are then left without an edge. The number of the face is never given again.
    ///
    /// # Parameters
    /// - `face`: the face to remove.
    ///
    /// # Preconditions
    /// The builder holds the face.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, ElementKind};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// let face = builder.add_face(&corners);
    /// builder.remove_face(face);
    /// let cage = builder.finish().cage;
    /// // Nothing is left of the triangle, and its numbers are used up.
    /// assert!(cage.is_empty() && cage.vertex_count() == 0);
    /// assert_eq!(cage.next_number(ElementKind::Face), 2);
    /// ```
    pub fn remove_face(&mut self, face: CageFaceId) {
        let removed = self.cage.faces.remove(face);
        self.cage.numbers.faces.remove(&removed.number);
        self.cage.invalidate_topology();
        self.leftovers = true;
    }

    /// Moves a vertex.
    ///
    /// # Parameters
    /// - `vertex`: the vertex.
    /// - `position`: its new position.
    ///
    /// # Preconditions
    /// The builder holds the vertex.
    pub fn set_position(&mut self, vertex: CageVertexId, position: Vec3) {
        self.cage.vertices.get_mut(vertex).position = position;
    }

    /// Tags a vertex as a corner or removes the tag.
    ///
    /// # Parameters
    /// - `vertex`: the vertex.
    /// - `corner`: whether it is a corner.
    ///
    /// # Preconditions
    /// The builder holds the vertex.
    pub fn set_corner(&mut self, vertex: CageVertexId, corner: bool) {
        self.cage.vertices.get_mut(vertex).corner = corner;
    }

    /// Freezes a vertex or thaws it.
    ///
    /// # Parameters
    /// - `vertex`: the vertex.
    /// - `frozen`: whether no operation may move or remove it.
    ///
    /// # Preconditions
    /// The builder holds the vertex.
    pub fn set_frozen(&mut self, vertex: CageVertexId, frozen: bool) {
        self.cage.vertices.get_mut(vertex).frozen = frozen;
    }

    /// Sets the tag of an edge.
    ///
    /// # Parameters
    /// - `edge`: the edge.
    /// - `sharpness`: its tag.
    ///
    /// # Preconditions
    /// The builder holds the edge; the sharpness is valid ([`Sharpness::is_valid`]).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, Sharpness};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let [a, b, c] = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&[a, b, c]);
    /// let edge = builder.edge_between(a, b).expect("a side of the triangle");
    /// builder.set_sharpness(edge, Sharpness::Semi(1.5));
    /// assert_eq!(builder.finish().cage.edge(edge).sharpness(), Sharpness::Semi(1.5));
    /// ```
    pub fn set_sharpness(&mut self, edge: CageEdgeId, sharpness: Sharpness) {
        assert!(sharpness.is_valid(), "the sharpness {sharpness:?} is outside its range");
        self.cage.edges.get_mut(edge).sharpness = sharpness;
    }

    /// The cage, after the elements left without faces are removed.
    ///
    /// # Returns
    /// The cage and the elements the builder created that it still holds.
    ///
    /// # Cost
    /// O(1) if no face was removed or replaced, otherwise O(faces + edges).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let built = builder.finish();
    /// assert_eq!((built.created.vertices.len(), built.created.edges.len(), built.created.faces.len()), (3, 3, 1));
    /// ```
    pub fn finish(mut self) -> Built {
        if self.leftovers {
            self.collect_leftovers();
        }
        let cage = self.cage;
        let created = Elements {
            vertices: self
                .created
                .vertices
                .into_iter()
                .filter(|&v| cage.try_vertex(v).is_some())
                .collect(),
            edges: self
                .created
                .edges
                .into_iter()
                .filter(|&e| cage.try_edge(e).is_some())
                .collect(),
            faces: self
                .created
                .faces
                .into_iter()
                .filter(|&f| cage.try_face(f).is_some())
                .collect(),
        };
        Built { cage, created }
    }

    /// The index of the edges by their ends, built on first use.
    fn index(&mut self) -> &mut BTreeMap<[CageVertexId; 2], CageEdgeId> {
        let cage = &self.cage;
        self.edge_index.get_or_insert_with(|| {
            cage.edges()
                .map(|(id, edge)| {
                    let [a, b] = edge.vertices();
                    (key(a, b), id)
                })
                .collect()
        })
    }

    /// Creates the edges of the sides of a face with these corners that the cage does not have.
    fn ensure_edges(&mut self, corners: &[CageVertexId]) {
        assert!(
            (3..=FACE_SIDES_MAX).contains(&corners.len()),
            "a face has 3 to {FACE_SIDES_MAX} corners, got {}",
            corners.len()
        );
        for &corner in corners {
            // Reading the vertex checks that it exists.
            self.cage.vertex(corner);
        }
        for (side, &from) in corners.iter().enumerate() {
            let to = corners[(side + 1) % corners.len()];
            if self.edge_between(from, to).is_some() {
                continue;
            }
            let number = self.cage.numbers.counters.next(Token::CageEdge);
            let id = self.cage.edges.insert(CageEdge {
                number,
                vertices: [from, to],
                sharpness: Sharpness::Smooth,
            });
            self.cage.numbers.edges.set(number, id);
            self.index().insert(key(from, to), id);
            self.created.edges.push(id);
        }
        self.cage.invalidate_topology();
    }

    /// Removes the edges no face has as a side, and the vertices no edge ends at.
    fn collect_leftovers(&mut self) {
        let mut used = vec![false; self.cage.edges.id_count() as usize];
        let sides: Vec<[CageVertexId; 2]> = self
            .cage
            .faces()
            .flat_map(|(_, face)| {
                let corners = face.corners();
                (0..corners.len())
                    .map(|side| key(corners[side], corners[(side + 1) % corners.len()]))
                    .collect::<Vec<_>>()
            })
            .collect();
        for side in sides {
            if let Some(edge) = self.edge_between(side[0], side[1]) {
                used[edge.index() as usize] = true;
            }
        }
        let unused: Vec<CageEdgeId> = self
            .cage
            .edges()
            .map(|(id, _)| id)
            .filter(|&id| !used[id.index() as usize])
            .collect();
        for id in unused {
            let removed = self.cage.edges.remove(id);
            self.cage.numbers.edges.remove(&removed.number);
            self.index().remove(&key(removed.vertices[0], removed.vertices[1]));
        }
        let mut touched = vec![false; self.cage.vertices.id_count() as usize];
        for (_, edge) in self.cage.edges() {
            for end in edge.vertices() {
                touched[end.index() as usize] = true;
            }
        }
        let isolated: Vec<CageVertexId> = self
            .cage
            .vertices()
            .map(|(id, _)| id)
            .filter(|&id| !touched[id.index() as usize])
            .collect();
        for id in isolated {
            let removed = self.cage.vertices.remove(id);
            self.cage.numbers.vertices.remove(&removed.number);
        }
        self.cage.invalidate_topology();
        self.leftovers = false;
    }
}
