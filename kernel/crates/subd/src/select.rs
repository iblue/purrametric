//! Selection queries: the sets of elements a selection tool asks the cage for. The user interface never walks the
//! cage; it sends a query and shows what [`Cage::select`] answers.
//!
//! Every query is a function of the cage and its arguments only, and every answer lists each kind of element in
//! ascending order of the numbers of the elements, so that the same cage and query give the same answer on every
//! platform. A handle that names no element of the cage is ignored.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use crate::VertexKind;
use crate::cage::{Cage, Element, Elements};
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId, EdgeIndex, FaceIndex, VertexIndex};
use crate::sharpness::Sharpness;
use crate::topology::CageTopology;
use crate::walk::QUAD_SIDES;

/// Which kinds of elements a query is about: the kinds a click picks, several of which may be on.
///
/// # Examples
/// ```
/// use pm_subd::ElementKinds;
///
/// assert!(ElementKinds::ALL.vertices && !ElementKinds::FACES.vertices);
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ElementKinds {
    /// Vertices are in.
    pub vertices: bool,
    /// Edges are in.
    pub edges: bool,
    /// Faces are in.
    pub faces: bool,
}

impl ElementKinds {
    /// All three kinds.
    pub const ALL: ElementKinds = ElementKinds {
        vertices: true,
        edges: true,
        faces: true,
    };
    /// Vertices only.
    pub const VERTICES: ElementKinds = ElementKinds {
        vertices: true,
        edges: false,
        faces: false,
    };
    /// Edges only.
    pub const EDGES: ElementKinds = ElementKinds {
        vertices: false,
        edges: true,
        faces: false,
    };
    /// Faces only.
    pub const FACES: ElementKinds = ElementKinds {
        vertices: false,
        edges: false,
        faces: true,
    };
}

/// The sets Select Similar offers: every element of the cage that has the property, whatever is selected.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SimilarKind {
    /// The edges tagged `Crease`.
    CreasedEdges,
    /// The edges tagged `Semi`.
    SemiSharpEdges,
    /// The edges with one face.
    BoundaryEdges,
    /// The vertices that are irregular by the table of the surface of a cage, with the tags as they are on the cage: a
    /// vertex with a semi-sharp edge is irregular (its sharpness has not decayed); a smooth vertex is regular with four
    /// faces around it, a crease vertex with two faces in each of its sectors, a corner with one; a dart is irregular.
    IrregularVertices,
    /// The faces that do not have four sides.
    NonQuadFaces,
}

/// A selection query, answered by [`Cage::select`].
#[derive(Clone, Debug, PartialEq)]
pub enum SelectQuery {
    /// The edge loop through an edge (its edges and vertices).
    Loop(CageEdgeId),
    /// The edge ring through an edge (its edges).
    Ring(CageEdgeId),
    /// The face loop through two adjacent faces (its faces).
    FaceLoop([CageFaceId; 2]),
    /// The selection widened by one ring: of each kind in it, the elements that touch the selection. A vertex touches
    /// the vertices at the other ends of its edges, an edge the edges that share a vertex with it, a face the faces that
    /// share a vertex with it.
    Grow(Elements),
    /// The selection narrowed by one ring: of each kind in it, the elements that touch only selected elements of their
    /// kind (in the sense of [`SelectQuery::Grow`]). Shrinking what growing made gives back at least the selection.
    Shrink(Elements),
    /// The shortest chain of elements between two: between two faces the faces through shared edges; otherwise the
    /// vertices and edges of the path with the fewest edges from a vertex of the first to a vertex of the second. Among
    /// the paths of equal length the one whose vertex numbers are smallest, compared from the start. The two elements
    /// are in the answer; two elements with no path between them (in different components) give just the two.
    Between([Element; 2]),
    /// Everything in the components of the selection: all their vertices, edges and faces.
    Linked(Elements),
    /// Every element of the cage that has a property.
    Similar(SimilarKind),
    /// Every element of the chosen kinds.
    All(ElementKinds),
    /// The elements of the chosen kinds that the selection does not hold.
    Invert {
        /// The selection to invert.
        selection: Elements,
        /// The kinds to invert in.
        kinds: ElementKinds,
    },
}

/// The elements a query collects, as dense indices, before they are turned into handles in the order of their numbers.
#[derive(Default)]
struct Found {
    vertices: BTreeSet<VertexIndex>,
    edges: BTreeSet<EdgeIndex>,
    faces: BTreeSet<FaceIndex>,
}

impl Cage {
    /// Answers a selection query.
    ///
    /// # Parameters
    /// - `query`: what to select; see [`SelectQuery`] for the meaning of each query.
    ///
    /// # Returns
    /// The elements, each kind in ascending order of the numbers of its elements. Handles in the query that name no
    /// element of the cage select nothing.
    ///
    /// # Preconditions
    /// The cage is valid ([`Cage::check`]).
    ///
    /// # Cost
    /// O(elements) for a query that walks the whole cage ([`SelectQuery::Linked`], [`SelectQuery::Between`], loops,
    /// [`SelectQuery::Similar`], [`SelectQuery::All`]), O(selection · valence) for grow and shrink, plus the sort of
    /// the answer.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, Cage, CageOp, ElementKinds, NoGeometry, Placement, PlaneParameters, SelectQuery};
    ///
    /// let parameters = PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 2.0,
    ///     faces: [2, 2],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Plane(parameters), &NoGeometry).expect("a plane").cage;
    /// // Four faces, twelve edges and nine vertices.
    /// let everything = cage.select(&SelectQuery::All(ElementKinds::ALL));
    /// assert_eq!((everything.faces.len(), everything.edges.len(), everything.vertices.len()), (4, 12, 9));
    /// ```
    pub fn select(&self, query: &SelectQuery) -> Elements {
        let topology = self.topology();
        let mut found = Found::default();
        match query {
            SelectQuery::Loop(edge) => {
                if let Some(edge) = topology.edge_index(*edge) {
                    let walked = topology.edge_loop(edge);
                    found.edges.extend(walked.edges);
                    found.vertices.extend(walked.vertices);
                }
            }
            SelectQuery::Ring(edge) => {
                if let Some(edge) = topology.edge_index(*edge) {
                    let ring = topology.edge_ring(edge, topology.edge_ends(edge)[0]);
                    found.edges.extend(ring.edges);
                }
            }
            SelectQuery::FaceLoop([a, b]) => {
                if let (Some(a), Some(b)) = (topology.face_index(*a), topology.face_index(*b)) {
                    found.faces.extend(topology.face_loop(a, b));
                }
            }
            SelectQuery::Grow(selection) => self.grow(topology, &self.indexed(topology, selection), &mut found),
            SelectQuery::Shrink(selection) => self.shrink(topology, &self.indexed(topology, selection), &mut found),
            SelectQuery::Between(pair) => self.between(topology, pair, &mut found),
            SelectQuery::Linked(selection) => self.linked(topology, &self.indexed(topology, selection), &mut found),
            SelectQuery::Similar(kind) => self.similar(topology, *kind, &mut found),
            SelectQuery::All(kinds) => Self::everything(topology, *kinds, &mut found),
            SelectQuery::Invert { selection, kinds } => {
                let selected = self.indexed(topology, selection);
                Self::everything(topology, *kinds, &mut found);
                found.vertices.retain(|v| !selected.vertices.contains(v));
                found.edges.retain(|e| !selected.edges.contains(e));
                found.faces.retain(|f| !selected.faces.contains(f));
            }
        }
        self.handles(topology, found)
    }

    /// The elements of a selection as dense indices; handles the cage does not hold are dropped.
    fn indexed(&self, topology: &CageTopology, selection: &Elements) -> Found {
        Found {
            vertices: selection
                .vertices
                .iter()
                .filter_map(|&v| topology.vertex_index(v))
                .collect(),
            edges: selection.edges.iter().filter_map(|&e| topology.edge_index(e)).collect(),
            faces: selection.faces.iter().filter_map(|&f| topology.face_index(f)).collect(),
        }
    }

    /// The handles of the found elements, each kind in ascending order of the numbers.
    fn handles(&self, topology: &CageTopology, found: Found) -> Elements {
        let mut vertices: Vec<CageVertexId> = found.vertices.iter().map(|&v| topology.vertex_id(v)).collect();
        let mut edges: Vec<CageEdgeId> = found.edges.iter().map(|&e| topology.edge_id(e)).collect();
        let mut faces: Vec<CageFaceId> = found.faces.iter().map(|&f| topology.face_id(f)).collect();
        vertices.sort_by_key(|&v| self.vertex(v).number());
        edges.sort_by_key(|&e| self.edge(e).number());
        faces.sort_by_key(|&f| self.face(f).number());
        Elements { vertices, edges, faces }
    }

    /// Every element of the chosen kinds.
    fn everything(topology: &CageTopology, kinds: ElementKinds, found: &mut Found) {
        if kinds.vertices {
            found
                .vertices
                .extend((0..topology.vertex_count()).map(VertexIndex::from_at));
        }
        if kinds.edges {
            found.edges.extend((0..topology.edge_count()).map(EdgeIndex::from_at));
        }
        if kinds.faces {
            found.faces.extend((0..topology.face_count()).map(FaceIndex::from_at));
        }
    }

    /// The vertices that touch a vertex: the other ends of its edges.
    fn touching_vertices(topology: &CageTopology, vertex: VertexIndex) -> Vec<VertexIndex> {
        topology
            .vertex_edges(vertex)
            .into_iter()
            .map(|edge| topology.other_end(edge, vertex))
            .collect()
    }

    /// The edges that touch an edge: those that share a vertex with it.
    fn touching_edges(topology: &CageTopology, edge: EdgeIndex) -> Vec<EdgeIndex> {
        topology
            .edge_ends(edge)
            .into_iter()
            .flat_map(|end| topology.vertex_edges(end))
            .collect()
    }

    /// The faces that touch a face: those that share a vertex with it.
    fn touching_faces(topology: &CageTopology, face: FaceIndex) -> Vec<FaceIndex> {
        topology
            .face_vertices(face)
            .flat_map(|corner| topology.vertex_faces(corner))
            .collect()
    }

    /// Grow: the selection and what touches it, of each kind that is in the selection.
    fn grow(&self, topology: &CageTopology, selection: &Found, found: &mut Found) {
        for &vertex in &selection.vertices {
            found.vertices.insert(vertex);
            found.vertices.extend(Self::touching_vertices(topology, vertex));
        }
        for &edge in &selection.edges {
            found.edges.extend(Self::touching_edges(topology, edge));
        }
        for &face in &selection.faces {
            found.faces.extend(Self::touching_faces(topology, face));
        }
    }

    /// Shrink: of each kind, the selected elements that touch only selected ones.
    fn shrink(&self, topology: &CageTopology, selection: &Found, found: &mut Found) {
        for &vertex in &selection.vertices {
            let inside = Self::touching_vertices(topology, vertex)
                .iter()
                .all(|touching| selection.vertices.contains(touching));
            if inside {
                found.vertices.insert(vertex);
            }
        }
        for &edge in &selection.edges {
            if Self::touching_edges(topology, edge)
                .iter()
                .all(|touching| selection.edges.contains(touching))
            {
                found.edges.insert(edge);
            }
        }
        for &face in &selection.faces {
            if Self::touching_faces(topology, face)
                .iter()
                .all(|touching| selection.faces.contains(touching))
            {
                found.faces.insert(face);
            }
        }
    }

    /// Between: the shortest chain of elements between two.
    fn between(&self, topology: &CageTopology, pair: &[Element; 2], found: &mut Found) {
        let [first, second] = *pair;
        let is_held = |element: Element| match element {
            Element::Vertex(id) => topology.vertex_index(id).is_some(),
            Element::Edge(id) => topology.edge_index(id).is_some(),
            Element::Face(id) => topology.face_index(id).is_some(),
        };
        if !is_held(first) || !is_held(second) {
            return;
        }
        for element in [first, second] {
            match element {
                Element::Vertex(id) => {
                    found.vertices.insert(topology.vertex_index(id).expect("held above"));
                }
                Element::Edge(id) => {
                    found.edges.insert(topology.edge_index(id).expect("held above"));
                }
                Element::Face(id) => {
                    found.faces.insert(topology.face_index(id).expect("held above"));
                }
            }
        }
        if let (Element::Face(a), Element::Face(b)) = (first, second) {
            let (a, b) = (
                topology.face_index(a).expect("held above"),
                topology.face_index(b).expect("held above"),
            );
            found.faces.extend(self.face_path(topology, a, b));
            return;
        }
        let starts = Self::element_vertices(topology, first);
        let goals = Self::element_vertices(topology, second);
        if let Some((vertices, edges)) = self.vertex_path(topology, &starts, &goals) {
            found.vertices.extend(vertices);
            found.edges.extend(edges);
        }
    }

    /// The dense indices of the vertices of an element: itself, the ends of an edge, the corners of a face.
    fn element_vertices(topology: &CageTopology, element: Element) -> Vec<VertexIndex> {
        match element {
            Element::Vertex(id) => vec![topology.vertex_index(id).expect("a held vertex")],
            Element::Edge(id) => topology
                .edge_ends(topology.edge_index(id).expect("a held edge"))
                .to_vec(),
            Element::Face(id) => topology
                .face_vertices(topology.face_index(id).expect("a held face"))
                .collect(),
        }
    }

    /// The shortest path in the graph of vertices and edges from any of `starts` to any of `goals`, with the smallest
    /// vertex numbers among the shortest, compared from the start: its vertices and its edges. Empty if no vertex of
    /// `goals` can be reached.
    fn vertex_path(
        &self,
        topology: &CageTopology,
        starts: &[VertexIndex],
        goals: &[VertexIndex],
    ) -> Option<(Vec<VertexIndex>, Vec<EdgeIndex>)> {
        let number = |v: VertexIndex| self.vertex(topology.vertex_id(v)).number();
        // The distance to the nearest goal, by a search that starts at all goals.
        let mut distance: BTreeMap<VertexIndex, usize> = goals.iter().map(|&goal| (goal, 0)).collect();
        let mut queue: VecDeque<VertexIndex> = goals.iter().copied().collect();
        while let Some(vertex) = queue.pop_front() {
            let next = distance[&vertex] + 1;
            for touching in Self::touching_vertices(topology, vertex) {
                if let std::collections::btree_map::Entry::Vacant(slot) = distance.entry(touching) {
                    slot.insert(next);
                    queue.push_back(touching);
                }
            }
        }
        let mut here = starts
            .iter()
            .copied()
            .filter(|v| distance.contains_key(v))
            .min_by_key(|&v| (distance[&v], number(v)))?;
        let mut vertices = vec![here];
        let mut edges = Vec::new();
        while distance[&here] > 0 {
            let want = distance[&here] - 1;
            let (edge, step) = topology
                .vertex_edges(here)
                .into_iter()
                .map(|edge| (edge, topology.other_end(edge, here)))
                .filter(|(_, other)| distance.get(other) == Some(&want))
                .min_by_key(|&(_, other)| number(other))
                .expect("a vertex at distance d > 0 has a neighbour at distance d - 1");
            edges.push(edge);
            vertices.push(step);
            here = step;
        }
        Some((vertices, edges))
    }

    /// The shortest path between two faces through shared edges, with the smallest face numbers among the shortest,
    /// compared from the start; just the two faces if no path exists.
    fn face_path(&self, topology: &CageTopology, from: FaceIndex, to: FaceIndex) -> Vec<FaceIndex> {
        let number = |f: FaceIndex| self.face(topology.face_id(f)).number();
        let neighbours = |face: FaceIndex| -> Vec<FaceIndex> {
            topology
                .face_half_edges(face)
                .filter_map(|h| topology.twin(h).map(|twin| topology.face(twin)))
                .collect()
        };
        let mut distance: BTreeMap<FaceIndex, usize> = BTreeMap::from([(to, 0)]);
        let mut queue = VecDeque::from([to]);
        while let Some(face) = queue.pop_front() {
            let next = distance[&face] + 1;
            for touching in neighbours(face) {
                if let std::collections::btree_map::Entry::Vacant(slot) = distance.entry(touching) {
                    slot.insert(next);
                    queue.push_back(touching);
                }
            }
        }
        if !distance.contains_key(&from) {
            return vec![from, to];
        }
        let mut path = vec![from];
        let mut here = from;
        while distance[&here] > 0 {
            let want = distance[&here] - 1;
            here = neighbours(here)
                .into_iter()
                .filter(|other| distance.get(other) == Some(&want))
                .min_by_key(|&other| number(other))
                .expect("a face at distance d > 0 has a neighbour at distance d - 1");
            path.push(here);
        }
        path
    }

    /// Linked: all elements of the components the selection touches.
    fn linked(&self, topology: &CageTopology, selection: &Found, found: &mut Found) {
        let mut components = BTreeSet::new();
        for &face in &selection.faces {
            components.insert(topology.component_of(face));
        }
        for &edge in &selection.edges {
            components.insert(topology.component_of(topology.edge_faces(edge).0));
        }
        for &vertex in &selection.vertices {
            components.insert(topology.component_of(topology.face(topology.outgoing(vertex))));
        }
        for face in 0..topology.face_count() {
            let face = FaceIndex::from_at(face);
            if components.contains(&topology.component_of(face)) {
                found.faces.insert(face);
                for h in topology.face_half_edges(face) {
                    found.vertices.insert(topology.origin(h));
                    found.edges.insert(topology.edge(h));
                }
            }
        }
    }

    /// Similar: every element with the property.
    fn similar(&self, topology: &CageTopology, kind: SimilarKind, found: &mut Found) {
        match kind {
            SimilarKind::CreasedEdges | SimilarKind::SemiSharpEdges => {
                for e in 0..topology.edge_count() {
                    let edge = EdgeIndex::from_at(e);
                    let tag = self.edge(topology.edge_id(edge)).sharpness();
                    let wanted = match kind {
                        SimilarKind::CreasedEdges => tag == Sharpness::Crease,
                        _ => matches!(tag, Sharpness::Semi(_)),
                    };
                    if wanted {
                        found.edges.insert(edge);
                    }
                }
            }
            SimilarKind::BoundaryEdges => {
                found.edges.extend(
                    (0..topology.edge_count())
                        .map(EdgeIndex::from_at)
                        .filter(|&edge| topology.is_boundary_edge(edge)),
                );
            }
            SimilarKind::IrregularVertices => {
                found.vertices.extend(
                    (0..topology.vertex_count())
                        .map(VertexIndex::from_at)
                        .filter(|&vertex| self.is_irregular_vertex(vertex)),
                );
            }
            SimilarKind::NonQuadFaces => {
                found.faces.extend(
                    (0..topology.face_count())
                        .map(FaceIndex::from_at)
                        .filter(|&face| topology.face_sides(face) != QUAD_SIDES),
                );
            }
        }
    }

    /// True if a vertex is irregular by the table of the surface of a cage, with the tags as they are on the cage.
    ///
    /// A vertex is regular if no semi-sharp edge ends at it and each of its sectors is regular for its kind: the whole
    /// cycle of four faces for a smooth vertex, two faces for a crease, one face for a corner (also an automatic
    /// corner). A dart is irregular.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the vertex in the topology of this cage.
    ///
    /// # Preconditions
    /// The cage is valid ([`Cage::check`]).
    ///
    /// # Cost
    /// O(valence), an allocation per sector.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, Cage, CageOp, NoGeometry, Placement, PlaneParameters, VertexIndex};
    ///
    /// let parameters = PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 2.0,
    ///     faces: [2, 2],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Plane(parameters), &NoGeometry).expect("a plane").cage;
    /// // The vertex in the middle of a grid has four faces: regular. The vertices of the boundary are creases of two
    /// // faces or corners of one: regular too.
    /// assert!((0..9).all(|v| !cage.is_irregular_vertex(VertexIndex::from_at(v))));
    /// ```
    pub fn is_irregular_vertex(&self, vertex: VertexIndex) -> bool {
        let topology = self.topology();
        let semi_sharp = topology
            .vertex_edges(vertex)
            .into_iter()
            .any(|edge| matches!(self.edge(topology.edge_id(edge)).sharpness(), Sharpness::Semi(_)));
        if semi_sharp {
            return true;
        }
        let kind = self.vertex_kind(vertex);
        let sectors = self.sectors(vertex);
        match kind {
            VertexKind::Smooth => sectors.iter().any(|sector| !sector.closed || sector.faces.len() != 4),
            VertexKind::Dart => true,
            VertexKind::Crease => sectors.iter().any(|sector| sector.faces.len() != 2),
            VertexKind::Corner | VertexKind::AutomaticCorner => sectors.iter().any(|sector| sector.faces.len() != 1),
        }
    }
}

#[cfg(test)]
#[path = "select_tests.rs"]
mod tests;
