//! The cage: vertices, edges and faces with their tags, in persistent arenas, and the numbers that name them.

use std::sync::Arc;

use pm_arena::{Arena, PersistentMap, SmallList};
use pm_cache::Cache;
use pm_errors::{Bug, BugKind};
use pm_naming::{Name, NameCounters, Token};
use pm_numerics::Vec3;
use pm_trace::Module;

use crate::error::CageError;
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId};
use crate::layout::LayoutSlot;
use crate::sharpness::Sharpness;
use crate::symmetry::Symmetry;
use crate::topology::CageTopology;

/// Corners of a face that live inside the face without allocation: faces of quads are the normal case.
pub(crate) const FACE_CORNERS_INLINE: usize = 4;

/// A vertex of a cage.
///
/// Invariant: `number` is the number the cage's number map holds for this vertex, assigned by the builder that created
/// it and never changed.
///
/// # Cost
/// 40 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct CageVertex {
    pub(crate) number: u32,
    pub(crate) position: Vec3,
    pub(crate) corner: bool,
    pub(crate) frozen: bool,
}

impl CageVertex {
    /// The number of the vertex: its identity that survives a file, and what its name is made of.
    pub fn number(&self) -> u32 {
        self.number
    }

    /// The position of the vertex.
    pub fn position(&self) -> Vec3 {
        self.position
    }

    /// True if the vertex is tagged as a corner: a sharp point the surface passes through, with no crease running
    /// smoothly through it.
    pub fn is_corner(&self) -> bool {
        self.corner
    }

    /// True if no operation moves or removes the vertex.
    pub fn is_frozen(&self) -> bool {
        self.frozen
    }
}

/// An edge of a cage.
///
/// Invariant: `number` is the number the cage's number map holds for this edge; `vertices` are its two ends in the
/// order of the face that created it. Whether the ends are distinct vertices of the cage is an invariant of the cage,
/// checked by [`Cage::check`].
///
/// # Cost
/// 24 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct CageEdge {
    pub(crate) number: u32,
    pub(crate) vertices: [CageVertexId; 2],
    pub(crate) sharpness: Sharpness,
}

impl CageEdge {
    /// The number of the edge.
    pub fn number(&self) -> u32 {
        self.number
    }

    /// The two ends of the edge.
    pub fn vertices(&self) -> [CageVertexId; 2] {
        self.vertices
    }

    /// The tag of the edge.
    pub fn sharpness(&self) -> Sharpness {
        self.sharpness
    }
}

/// A face of a cage.
///
/// Invariant: `number` is the number the cage's number map holds for this face; `corners` are the vertices of the face
/// in the order of its boundary, counter-clockwise seen from the side its normal points to. Their count and distinctness are
/// invariants of the cage, checked by [`Cage::check`].
///
/// # Cost
/// 32 bytes with up to four corners inline, a heap allocation beyond.
#[derive(Clone, Debug, PartialEq)]
pub struct CageFace {
    pub(crate) number: u32,
    pub(crate) corners: SmallList<CageVertexId, FACE_CORNERS_INLINE>,
}

impl CageFace {
    /// The number of the face.
    pub fn number(&self) -> u32 {
        self.number
    }

    /// The vertices of the face in the order of its boundary.
    pub fn corners(&self) -> &[CageVertexId] {
        self.corners.as_slice()
    }
}

/// The three kinds of elements of a cage.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ElementKind {
    /// A vertex.
    Vertex,
    /// An edge.
    Edge,
    /// A face.
    Face,
}

impl ElementKind {
    /// The token the names of the elements of this kind are numbered under.
    pub fn token(self) -> Token {
        match self {
            ElementKind::Vertex => Token::CageVertex,
            ElementKind::Edge => Token::CageEdge,
            ElementKind::Face => Token::CageFace,
        }
    }
}

/// One element of a cage, by its handle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Element {
    /// A vertex.
    Vertex(CageVertexId),
    /// An edge.
    Edge(CageEdgeId),
    /// A face.
    Face(CageFaceId),
}

impl Element {
    /// The kind of the element.
    pub fn kind(self) -> ElementKind {
        match self {
            Element::Vertex(_) => ElementKind::Vertex,
            Element::Edge(_) => ElementKind::Edge,
            Element::Face(_) => ElementKind::Face,
        }
    }
}

/// Sets of elements of a cage, by their handles: what an operation created, what it leaves selected.
///
/// Invariant: none beyond the handles belonging to the cage the set is about; the lists are in ascending order of the
/// handles without repeats when an operation returns them.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Elements {
    /// The vertices.
    pub vertices: Vec<CageVertexId>,
    /// The edges.
    pub edges: Vec<CageEdgeId>,
    /// The faces.
    pub faces: Vec<CageFaceId>,
}

impl Elements {
    /// True if the set has no element.
    pub fn is_empty(&self) -> bool {
        self.vertices.is_empty() && self.edges.is_empty() && self.faces.is_empty()
    }
}

/// The numbers of the elements of a cage: for every kind the map from number to handle, and the next number to give.
///
/// Invariant: a number is never given twice, also not after its element was removed (the counters only grow); the map
/// of a kind holds exactly the live elements of that kind under their numbers.
#[derive(Clone, Debug)]
pub(crate) struct CageNumbers {
    pub(crate) vertices: PersistentMap<u32, CageVertexId>,
    pub(crate) edges: PersistentMap<u32, CageEdgeId>,
    pub(crate) faces: PersistentMap<u32, CageFaceId>,
    pub(crate) counters: NameCounters,
}

/// A control cage: a polygonal mesh of vertices with positions, edges between two vertices and faces with three or
/// more vertices in order, with the tags that make its surface sharp where the designer wants it.
///
/// Invariants (those of the list in [`Invariant`](crate::Invariant)): every face has 3 to
/// [`FACE_SIDES_MAX`](crate::FACE_SIDES_MAX) distinct vertices, every edge two distinct vertices and at most one edge
/// joins two vertices; every edge has one or two faces and the faces around a vertex form one fan; the two faces of an
/// edge run through it in opposite directions; every vertex has at most [`VALENCE_MAX`](crate::VALENCE_MAX) edges;
/// every position is finite and inside the model space; the symmetry of a component, if any, holds ([`Symmetry`]). A
/// cage is built by a [`CageBuilder`](crate::CageBuilder),
/// which keeps the arenas and the numbers consistent, and an operation returns a cage only after [`Cage::check`]; a
/// cage read from a file is checked when it is read.
///
/// A cage is immutable: operations return a new cage, and a clone shares everything unchanged. The adjacency is not
/// stored in the elements; it is the dense half-edge index [`CageTopology`], built on first use and cached, and kept
/// while only positions and tags change.
///
/// # Cost
/// A vertex is 40 bytes, an edge 24, a face 32 (four corners inline), plus the overhead of the arenas and 24 bytes per
/// half-edge for the index; a clone is O(1).
#[derive(Clone, Debug)]
pub struct Cage {
    pub(crate) vertices: Arena<CageVertexId, CageVertex>,
    pub(crate) edges: Arena<CageEdgeId, CageEdge>,
    pub(crate) faces: Arena<CageFaceId, CageFace>,
    pub(crate) numbers: CageNumbers,
    /// The symmetric components, by the number of their anchor face, in ascending order of it.
    pub(crate) symmetries: Vec<Symmetry>,
    topology: Cache<Arc<CageTopology>>,
    pub(crate) layout_slot: LayoutSlot,
}

impl Default for Cage {
    fn default() -> Cage {
        Cage::new()
    }
}

impl Cage {
    /// The cage without elements.
    pub fn new() -> Cage {
        Cage {
            vertices: Arena::new(),
            edges: Arena::new(),
            faces: Arena::new(),
            numbers: CageNumbers {
                vertices: PersistentMap::new(),
                edges: PersistentMap::new(),
                faces: PersistentMap::new(),
                counters: NameCounters::new(),
            },
            symmetries: Vec::new(),
            topology: Cache::new(),
            layout_slot: LayoutSlot::default(),
        }
    }

    /// The vertex with this id.
    ///
    /// # Preconditions
    /// The cage holds the vertex; otherwise a bug.
    pub fn vertex(&self, id: CageVertexId) -> &CageVertex {
        self.vertices.get(id)
    }

    /// The edge with this id.
    ///
    /// # Preconditions
    /// The cage holds the edge; otherwise a bug.
    pub fn edge(&self, id: CageEdgeId) -> &CageEdge {
        self.edges.get(id)
    }

    /// The face with this id.
    ///
    /// # Preconditions
    /// The cage holds the face; otherwise a bug.
    pub fn face(&self, id: CageFaceId) -> &CageFace {
        self.faces.get(id)
    }

    /// The vertex with this id; empty if the cage does not hold it.
    pub fn try_vertex(&self, id: CageVertexId) -> Option<&CageVertex> {
        self.vertices.try_get(id)
    }

    /// The edge with this id; empty if the cage does not hold it.
    pub fn try_edge(&self, id: CageEdgeId) -> Option<&CageEdge> {
        self.edges.try_get(id)
    }

    /// The face with this id; empty if the cage does not hold it.
    pub fn try_face(&self, id: CageFaceId) -> Option<&CageFace> {
        self.faces.try_get(id)
    }

    /// The vertices in ascending order of their handles, which for a cage built by a [`CageBuilder`](crate::CageBuilder)
    /// is the order of their creation.
    pub fn vertices(&self) -> impl Iterator<Item = (CageVertexId, &CageVertex)> + '_ {
        self.vertices.iter()
    }

    /// The edges in ascending order of their handles.
    pub fn edges(&self) -> impl Iterator<Item = (CageEdgeId, &CageEdge)> + '_ {
        self.edges.iter()
    }

    /// The faces in ascending order of their handles.
    pub fn faces(&self) -> impl Iterator<Item = (CageFaceId, &CageFace)> + '_ {
        self.faces.iter()
    }

    /// The number of vertices.
    pub fn vertex_count(&self) -> usize {
        self.vertices.live() as usize
    }

    /// The number of edges.
    pub fn edge_count(&self) -> usize {
        self.edges.live() as usize
    }

    /// The number of faces.
    pub fn face_count(&self) -> usize {
        self.faces.live() as usize
    }

    /// True if the cage has no face (and so, by its invariants, no element at all).
    pub fn is_empty(&self) -> bool {
        self.faces.live() == 0
    }

    /// The vertex with this number.
    ///
    /// # Cost
    /// One lookup in the persistent number map.
    pub fn vertex_by_number(&self, number: u32) -> Option<CageVertexId> {
        self.numbers.vertices.get(&number).copied()
    }

    /// The edge with this number.
    pub fn edge_by_number(&self, number: u32) -> Option<CageEdgeId> {
        self.numbers.edges.get(&number).copied()
    }

    /// The face with this number.
    pub fn face_by_number(&self, number: u32) -> Option<CageFaceId> {
        self.numbers.faces.get(&number).copied()
    }

    /// The number the next element of `kind` gets: above every number the cage has given, also to removed elements.
    pub fn next_number(&self, kind: ElementKind) -> u32 {
        self.numbers.counters.peek(kind.token())
    }

    /// The name of an element of this cage inside the feature that holds it, e.g. `Subd 1 / Face 12`.
    ///
    /// # Parameters
    /// - `feature`: the name of the feature the cage belongs to.
    /// - `element`: the handle of the element.
    ///
    /// # Preconditions
    /// The cage holds the element.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    /// use pm_subd::{Cage, CageBuilder, Element};
    /// use pm_numerics::Vec3;
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let a = builder.add_vertex(Vec3::ZERO);
    /// let cage = builder.finish().cage;
    /// let feature = Name::numbered(None, Token::Subd, 1);
    /// let name = cage.name_of(&feature, Element::Vertex(a));
    /// assert_eq!(name, Name::numbered(Some(feature), Token::CageVertex, cage.vertex(a).number()));
    /// ```
    pub fn name_of(&self, feature: &Name, element: Element) -> Name {
        let number = match element {
            Element::Vertex(id) => self.vertex(id).number,
            Element::Edge(id) => self.edge(id).number,
            Element::Face(id) => self.face(id).number,
        };
        Name::numbered(Some(feature.clone()), element.kind().token(), number)
    }

    /// The vertices a set of elements stands for: the vertices of the set, the ends of its edges and the corners of its
    /// faces, in ascending order of their handles, each once.
    ///
    /// # Parameters
    /// - `elements`: the set.
    ///
    /// # Preconditions
    /// The cage holds every element of the set; otherwise a bug.
    ///
    /// # Cost
    /// O(size of the set log size).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, Elements};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let [a, b, c] = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// let face = builder.add_face(&[a, b, c]);
    /// let edge = builder.edge_between(a, c).expect("a side of the triangle");
    /// let cage = builder.finish().cage;
    /// let faces = Elements { faces: vec![face], ..Elements::default() };
    /// assert_eq!(cage.vertices_of(&faces), vec![a, b, c]);
    /// // The ends of an edge, and a vertex given twice counts once.
    /// let mixed = Elements { vertices: vec![c, a], edges: vec![edge], ..Elements::default() };
    /// assert_eq!(cage.vertices_of(&mixed), vec![a, c]);
    /// ```
    pub fn vertices_of(&self, elements: &Elements) -> Vec<CageVertexId> {
        let mut vertices: Vec<CageVertexId> = elements.vertices.clone();
        for &edge in &elements.edges {
            vertices.extend(self.edge(edge).vertices());
        }
        for &face in &elements.faces {
            vertices.extend(self.face(face).corners());
        }
        vertices.sort();
        vertices.dedup();
        vertices
    }

    /// The dense half-edge index of this version of the topology, built on the first call and cached.
    ///
    /// # Preconditions
    /// The cage meets the invariants of shape, manifold, orientation and valence ([`Cage::check`] reports them);
    /// otherwise a bug, because an operation returns only checked cages.
    ///
    /// # Cost
    /// O(elements) on the first call after a change of the topology, one atomic load afterwards.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// assert_eq!(cage.topology().half_edge_count(), 3);
    /// ```
    pub fn topology(&self) -> &Arc<CageTopology> {
        match self.try_topology() {
            Ok(topology) => topology,
            Err(violation) => Bug::raise(
                BugKind::Check,
                Module::Subd,
                Vec::new(),
                format!("the index of a cage that violates its invariants: {violation:?}"),
            ),
        }
    }

    /// The dense half-edge index, or the first violation of an invariant the index depends on.
    ///
    /// # Errors
    /// The variants of [`Invariant::Shape`](crate::Invariant::Shape), [`Invariant::Manifold`](crate::Invariant::Manifold),
    /// [`Invariant::Oriented`](crate::Invariant::Oriented) and [`Invariant::Valence`](crate::Invariant::Valence) that
    /// [`CageTopology::build`] lists.
    ///
    /// # Cost
    /// As [`Cage::topology`].
    pub fn try_topology(&self) -> Result<&Arc<CageTopology>, CageError> {
        if let Some(topology) = self.topology.get() {
            return Ok(topology);
        }
        let built = Arc::new(CageTopology::build(self)?);
        Ok(self.topology.get_or_build(|| built))
    }

    /// Drops the cached index: the set of elements changed.
    pub(crate) fn invalidate_topology(&mut self) {
        self.topology = Cache::new();
    }

    /// The volume the faces enclose, with the sign of their orientation: the sum over the faces of the signed
    /// tetrahedra from the origin to the triangles of the face fanned from its first corner. Positive for a closed
    /// component whose faces point outward; for a component with a boundary it depends on the origin and means
    /// nothing.
    ///
    /// # Preconditions
    /// The faces of the cage hold their vertices; otherwise a bug.
    ///
    /// # Cost
    /// O(corners), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 2.0,
    ///     height: 3.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// assert!((cage.signed_volume() - 6.0).abs() < 1e-12);
    /// ```
    pub fn signed_volume(&self) -> f64 {
        let mut six_volumes = 0.0;
        for (_, face) in self.faces() {
            let corners = face.corners();
            let first = self.vertex(corners[0]).position;
            for pair in corners[1..].windows(2) {
                let a = self.vertex(pair[0]).position;
                let b = self.vertex(pair[1]).position;
                six_volumes += first.dot(a.cross(b));
            }
        }
        six_volumes / SIX
    }
}

/// Six times the volume of a tetrahedron is the triple product of its edges from one corner: the sixth that turns the
/// sum of triple products into a volume.
const SIX: f64 = 6.0;
