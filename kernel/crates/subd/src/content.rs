//! The content of a cage as lists by number: what a file holds of a cage, and the cage it makes when read back with
//! the numbers every element had.

use pm_arena::SmallList;
use pm_numerics::Vec3;

use crate::cage::{Cage, CageEdge, CageFace, CageVertex, Element, ElementKind};
use crate::error::CageError;
use crate::sharpness::Sharpness;
use crate::symmetry::Symmetry;

/// A vertex with its number.
#[derive(Clone, Debug, PartialEq)]
pub struct VertexContent {
    /// The number of the vertex.
    pub number: u32,
    /// Where it lies.
    pub position: Vec3,
    /// Whether it is a corner.
    pub corner: bool,
    /// Whether no operation moves or removes it.
    pub frozen: bool,
}

/// An edge with its number, its two vertices by their numbers and its tag.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeContent {
    /// The number of the edge.
    pub number: u32,
    /// The numbers of its two vertices, in the order the edge holds them.
    pub vertices: [u32; 2],
    /// Its tag.
    pub sharpness: Sharpness,
}

/// A face with its number and its vertices by their numbers, in order.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceContent {
    /// The number of the face.
    pub number: u32,
    /// The numbers of its vertices in order.
    pub vertices: Vec<u32>,
}

/// The content of a cage: every element with its number, the next number of each kind and the symmetries of its
/// components.
///
/// Invariant: none; [`Cage::from_content`] checks that the numbers resolve, [`Cage::check`] the invariants of a cage,
/// the symmetric ones included (the anchor of a symmetry is a face of the cage, the domain lies inside its fundamental
/// domain, the expansion is a valid cage).
#[derive(Clone, Debug, PartialEq)]
pub struct CageContent {
    /// The vertices, in ascending order of their numbers.
    pub vertices: Vec<VertexContent>,
    /// The edges, in ascending order of their numbers.
    pub edges: Vec<EdgeContent>,
    /// The faces, in ascending order of their numbers.
    pub faces: Vec<FaceContent>,
    /// The next number of the vertices, the edges and the faces: above every number given so far, also to elements
    /// that were removed since.
    pub next: [u32; 3],
    /// The symmetries, each naming its component by the number of its anchor face, in ascending order of the numbers.
    pub symmetries: Vec<Symmetry>,
}

/// Why a [`CageContent`] makes no cage: a number that does not resolve.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ContentError {
    /// Two elements of one kind carry the same number.
    DuplicateNumber {
        /// The kind of the elements.
        kind: ElementKind,
        /// The number.
        number: u32,
    },
    /// An element carries a number that is not below the next number of its kind, so the number could be given again.
    NumberNotBelowNext {
        /// The kind of the element.
        kind: ElementKind,
        /// The number.
        number: u32,
    },
    /// An edge or a face names a vertex that the content does not have.
    VertexMissing {
        /// The kind of the element that names the vertex: an edge or a face.
        kind: ElementKind,
        /// The number of that element.
        number: u32,
        /// The number of the vertex that does not exist.
        vertex: u32,
    },
}

/// The kinds in the order of [`CageContent::next`].
const KINDS: [ElementKind; 3] = [ElementKind::Vertex, ElementKind::Edge, ElementKind::Face];

impl Cage {
    /// The content of the cage as lists by number, in ascending order of the numbers.
    ///
    /// # Cost
    /// O(elements log elements).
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
    /// let content = cage.content();
    /// assert_eq!((content.vertices.len(), content.edges.len(), content.faces.len()), (3, 3, 1));
    /// assert_eq!(content.next, [4, 4, 2]);
    /// // Reading it back gives the cage with the same numbers.
    /// assert_eq!(Cage::from_content(&content).expect("resolves").content(), content);
    /// ```
    pub fn content(&self) -> CageContent {
        let number_of = |id| self.vertex(id).number();
        let mut vertices: Vec<VertexContent> = self
            .vertices()
            .map(|(_, vertex)| VertexContent {
                number: vertex.number(),
                position: vertex.position(),
                corner: vertex.is_corner(),
                frozen: vertex.is_frozen(),
            })
            .collect();
        let mut edges: Vec<EdgeContent> = self
            .edges()
            .map(|(_, edge)| EdgeContent {
                number: edge.number(),
                vertices: edge.vertices().map(number_of),
                sharpness: edge.sharpness(),
            })
            .collect();
        let mut faces: Vec<FaceContent> = self
            .faces()
            .map(|(_, face)| FaceContent {
                number: face.number(),
                vertices: face.corners().iter().map(|&corner| number_of(corner)).collect(),
            })
            .collect();
        vertices.sort_by_key(|vertex| vertex.number);
        edges.sort_by_key(|edge| edge.number);
        faces.sort_by_key(|face| face.number);
        CageContent {
            vertices,
            edges,
            faces,
            next: KINDS.map(|kind| self.next_number(kind)),
            symmetries: self.symmetries.clone(),
        }
    }

    /// The cage with exactly the elements and numbers of `content`, as a file read back.
    ///
    /// The result is not checked against the invariants of a cage: whoever reads untrusted content calls
    /// [`Cage::check`] on it, which names the element that violates one; the symmetries are taken as they are and
    /// checked there as well.
    ///
    /// # Parameters
    /// - `content`: the lists by number.
    ///
    /// # Errors
    /// [`ContentError`] for a number given twice, a number that is not below the next number of its kind, and a vertex
    /// an edge or a face names that is not in the content.
    ///
    /// # Cost
    /// O(elements log elements).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageContent, ContentError, ElementKind, FaceContent, VertexContent};
    ///
    /// let vertex = |number, position| VertexContent { number, position, corner: false, frozen: false };
    /// let content = CageContent {
    ///     vertices: vec![vertex(1, Vec3::ZERO), vertex(1, Vec3::X)],
    ///     edges: Vec::new(),
    ///     faces: vec![FaceContent { number: 1, vertices: vec![1, 1, 1] }],
    ///     next: [2, 1, 2],
    ///     symmetries: Vec::new(),
    /// };
    /// assert_eq!(
    ///     Cage::from_content(&content).expect_err("a number twice"),
    ///     ContentError::DuplicateNumber { kind: ElementKind::Vertex, number: 1 }
    /// );
    /// ```
    pub fn from_content(content: &CageContent) -> Result<Cage, ContentError> {
        let mut cage = Cage::new();
        for (kind, next) in KINDS.into_iter().zip(content.next) {
            cage.numbers.counters.raise(kind.token(), next);
        }
        let below_next = |kind: ElementKind, number: u32| {
            let next = content.next[KINDS.iter().position(|&k| k == kind).expect("a listed kind")];
            if number < next {
                Ok(())
            } else {
                Err(ContentError::NumberNotBelowNext { kind, number })
            }
        };
        for vertex in &content.vertices {
            below_next(ElementKind::Vertex, vertex.number)?;
            if cage.numbers.vertices.get(&vertex.number).is_some() {
                return Err(ContentError::DuplicateNumber {
                    kind: ElementKind::Vertex,
                    number: vertex.number,
                });
            }
            let id = cage.vertices.insert(CageVertex {
                number: vertex.number,
                position: vertex.position,
                corner: vertex.corner,
                frozen: vertex.frozen,
            });
            cage.numbers.vertices.set(vertex.number, id);
        }
        let resolve = |kind, number, vertex: u32, cage: &Cage| {
            cage.numbers
                .vertices
                .get(&vertex)
                .copied()
                .ok_or(ContentError::VertexMissing { kind, number, vertex })
        };
        for edge in &content.edges {
            below_next(ElementKind::Edge, edge.number)?;
            if cage.numbers.edges.get(&edge.number).is_some() {
                return Err(ContentError::DuplicateNumber {
                    kind: ElementKind::Edge,
                    number: edge.number,
                });
            }
            let ends = [
                resolve(ElementKind::Edge, edge.number, edge.vertices[0], &cage)?,
                resolve(ElementKind::Edge, edge.number, edge.vertices[1], &cage)?,
            ];
            let id = cage.edges.insert(CageEdge {
                number: edge.number,
                vertices: ends,
                sharpness: edge.sharpness,
            });
            cage.numbers.edges.set(edge.number, id);
        }
        for face in &content.faces {
            below_next(ElementKind::Face, face.number)?;
            if cage.numbers.faces.get(&face.number).is_some() {
                return Err(ContentError::DuplicateNumber {
                    kind: ElementKind::Face,
                    number: face.number,
                });
            }
            let corners = face
                .vertices
                .iter()
                .map(|&vertex| resolve(ElementKind::Face, face.number, vertex, &cage))
                .collect::<Result<Vec<_>, _>>()?;
            let id = cage.faces.insert(CageFace {
                number: face.number,
                corners: SmallList::from_slice(&corners),
            });
            cage.numbers.faces.set(face.number, id);
        }
        cage.symmetries = content.symmetries.clone();
        cage.invalidate_topology();
        Ok(cage)
    }
}

impl CageError {
    /// The element a violation of an invariant is at, for an error that names one: the face, edge or vertex that
    /// breaks the invariant. Empty for the failures of an operation and for the violation of none element.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, Element};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let a = builder.add_vertex(Vec3::new(f64::NAN, 0.0, 0.0));
    /// let b = builder.add_vertex(Vec3::X);
    /// let c = builder.add_vertex(Vec3::Y);
    /// builder.add_face(&[a, b, c]);
    /// let violation = builder.finish().cage.check().expect_err("a position that is not finite");
    /// assert_eq!(violation.element(), Some(Element::Vertex(a)));
    /// ```
    pub fn element(&self) -> Option<Element> {
        match *self {
            CageError::FaceTooFewCorners(face)
            | CageError::FaceTooManyCorners(face)
            | CageError::FaceRepeatsVertex { face, .. }
            | CageError::FaceVertexMissing { face, .. }
            | CageError::FaceSideWithoutEdge { face, .. } => Some(Element::Face(face)),
            CageError::EdgeEndsEqual(edge)
            | CageError::EdgeVertexMissing { edge, .. }
            | CageError::DuplicateEdge { edge, .. }
            | CageError::EdgeWithoutFaces(edge)
            | CageError::EdgeTooManyFaces(edge)
            | CageError::EdgeNotOriented(edge)
            | CageError::SharpnessOutOfRange(edge) => Some(Element::Edge(edge)),
            CageError::VertexIsolated(vertex)
            | CageError::VertexNotAFan(vertex)
            | CageError::ValenceTooHigh(vertex)
            | CageError::PositionNotFinite(vertex)
            | CageError::PositionOutsideModel(vertex)
            | CageError::SymmetryVertexOutside(vertex)
            | CageError::SymmetryVertexOffPlane(vertex)
            | CageError::SymmetryBroken(vertex) => Some(Element::Vertex(vertex)),
            CageError::SymmetryOverlap(face) | CageError::SymmetryFaceInPlane(face) => Some(Element::Face(face)),
            CageError::SymmetryNotExpandable(element) => Some(element),
            _ => None,
        }
    }
}
