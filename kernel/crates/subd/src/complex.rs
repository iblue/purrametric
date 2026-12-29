//! The complex: the surface of a cage as patches on NURBS surfaces with their edges and vertices, as geometry and
//! incidences without topology of the kernel.

use std::ops::Range as IndexRange;
use std::sync::Arc;

use pm_geometry::{NurbsCurve, NurbsSurface};
use pm_numerics::{Range, Vec3};

/// Whether the rectangles of cells may reach across the edges of the cage.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum SubdFaces {
    /// A rectangle may continue across a cage edge where its cells continue each other.
    #[default]
    Merged,
    /// An edge of the cage is always the boundary of a face: no face reaches across it.
    PerCageFace,
}

/// The partition of regular cells and the rule for choosing the owner of their shared Edges.
///
/// Compact layouts always merge across cage edges. The variants enforce that invariant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Partition {
    /// Extend cuts through regular vertices and use degree and key to choose the owner.
    Standard(SubdFaces),
    /// Stop cuts at transverse creases and prefer longer sides at equal degree.
    Compact,
}

impl Partition {
    /// Whether this partition may merge cells across cage edges.
    pub(crate) fn faces(self) -> SubdFaces {
        match self {
            Self::Standard(option) => option,
            Self::Compact => SubdFaces::Merged,
        }
    }

    /// Every partition, for comparisons of the same cage.
    #[cfg(test)]
    pub(crate) const ALL: [Partition; 3] = [
        Self::Standard(SubdFaces::Merged),
        Self::Standard(SubdFaces::PerCageFace),
        Self::Compact,
    ];
}

/// The identity of a cell of the first level: the quarter of a face of the cage at one of its vertices.
///
/// Invariant: `face` is the number of a face of the cage and `corner` the number of one of its vertices. The numbers
/// are those of the names of the elements of the cage, so a key survives a file and edits elsewhere. Ordered by face
/// number, then vertex number.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct CellKey {
    /// The number of the face of the cage.
    pub face: u32,
    /// The number of the vertex of the cage, a corner of the face.
    pub corner: u32,
}

/// What the cells of a cap meet in: a vertex of the cage, or the face point of a face of the cage that is not a quad.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CapVertex {
    /// The vertex of the cage with this number.
    Vertex(u32),
    /// The face point of the face of the cage with this number.
    FacePoint(u32),
}

/// What a face of the complex is made of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FaceKind {
    /// A rectangle of regular cells: bicubic, one knot interval per cell.
    Rectangle,
    /// The patch of one cell of the cap of a fan: biquintic, one knot interval.
    Cap {
        /// Where the cells of the fan meet.
        vertex: CapVertex,
    },
    /// The patch of one cell of a corner sector without a cap: its frame, bicubic, one knot interval, whose edges along
    /// the spokes are sharp.
    CornerFrame {
        /// Where the cells of the fan meet.
        vertex: CapVertex,
    },
}

/// The use of an edge of the complex by a side of a face.
///
/// Invariant: `edge` is an index of [`Complex::edges`]. `range` is the part of the side that the edge covers, as an
/// interval of the parameter of the surface along the side (u along the sides at the least and the greatest v, v along
/// the others), always rising; for a side that closes (a ring of a periodic surface) it may run past the period.
/// `forward` says that the curve of the edge runs along the side in the direction in which the sides of the face are
/// listed, which is the direction of the Lane the edge makes in the parameter plane.
///
/// The surface of the face along the side over `range` and the curve of the edge over the range of the edge are the same
/// curve, the point at a fraction f of the one at the fraction f of the other, from the start of the range if `forward`
/// holds on a side that is listed with its parameter rising and from the end otherwise.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SideEdge {
    /// The edge, by its index.
    pub edge: usize,
    /// True if the curve of the edge runs in the direction of the side.
    pub forward: bool,
    /// The part of the side the edge covers, in the parameter of the surface along the side.
    pub range: Range,
}

/// A face of the complex: a surface with its place in the cage and its sides.
///
/// The sides are listed counter-clockwise around the knot rectangle of the surface: the side at the least v with u
/// rising, the side at the greatest u with v rising, the side at the greatest v with u falling, the side at the least
/// u with v falling. A direction in which the surface is periodic has no sides across it: a tube has two sides, the
/// ring at each end, a torus none. Each side lists its edges in order.
///
/// Invariants: the surface is regular (its normal vanishes nowhere in the range of its knots), and the curve of each edge
/// of a side is the iso-curve of the surface along the side up to rounding. `reversed` is true where the face must be
/// used with its normal reversed to face as the body needs it: `S_u × S_v` follows the orientation of the faces of the
/// cage, so a face is reversed only for the faces of a closed component whose cage has a negative volume, whose
/// material then lies on the other side. Established by [`Layout::surface`](crate::Layout::surface).
#[derive(Clone, Debug)]
pub struct ComplexFace {
    /// The surface.
    pub surface: NurbsSurface,
    /// The key of the face: of its smallest cell.
    pub key: CellKey,
    /// What the face is made of.
    pub kind: FaceKind,
    /// The edges along the four sides, the same for every complex of one layout.
    pub sides: Arc<[Vec<SideEdge>; 4]>,
    /// Whether the normal of the surface is to be reversed.
    pub reversed: bool,
}

/// An edge of the complex: a piece of the side of a face between two vertices, or a ring.
///
/// The curve is the iso-curve of the surface of one of the faces beside the edge along its side: of the face with the
/// lower degree, else of the one with the smaller key; the other face holds the same polynomial along the edge, up to
/// rounding. The edge is the part of the curve over `range`.
///
/// Invariants: `range` lies in the range of the knots of the curve; `ends` are indices of [`Complex::vertices`], and
/// absent exactly for a ring, a closed side of a periodic face without a vertex on it, whose curve is periodic. For an
/// edge with ends, the curve starts at `ends[0]` and ends at `ends[1]`. The use of a ring by the side of a face starts at
/// the place of the side where the curve of the ring starts, which for the second ring side of one face is shifted
/// against the first.
#[derive(Clone, Debug)]
pub struct ComplexEdge {
    /// The curve the edge lies on.
    pub curve: NurbsCurve,
    /// The part of the curve the edge is.
    pub range: Range,
    /// The vertices at the two ends; absent for a ring.
    pub ends: Option<[usize; 2]>,
    /// True along a crease of the cage, along a boundary of the cage and along the spokes of a corner without a cap.
    pub sharp: bool,
}

/// A connected component of the cage as a run of faces of the complex.
///
/// Invariant: `faces` is a range of [`Complex::faces`]; the faces of different components are not adjacent. `closed` is
/// true where the component of the cage has no boundary edge.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Component {
    /// The faces of the component, a range of the faces of the complex.
    pub faces: IndexRange<usize>,
    /// True if the component has no boundary.
    pub closed: bool,
}

/// The surface of a cage: its faces, edges and vertices, and the components.
///
/// The faces and the edges are shared (`Arc`): the complex that [`Layout::update`](crate::Layout::update) makes after an edit holds
/// the very faces of the previous one that the edit did not reach.
///
/// Invariants: every `SideEdge` of a face is an edge of the complex; every end of an edge is a vertex of the complex; the
/// faces of a component lie together, components in the order of their first face in the cage, faces within a
/// component in the order of their keys. Established by [`Layout::surface`](crate::Layout::surface).
///
/// # Cost
/// The faces: per face its surface (24 bytes per control point, 16 with the knots) and its sides, which the layout
/// holds once.
#[derive(Clone, Debug)]
pub struct Complex {
    pub(crate) components: Vec<Component>,
    pub(crate) faces: Vec<Arc<ComplexFace>>,
    pub(crate) edges: Vec<Arc<ComplexEdge>>,
    pub(crate) vertices: Vec<Vec3>,
    pub(crate) component_reversed: Vec<bool>,
}

impl Complex {
    /// The components of the cage, in the order of their first face.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// assert_eq!(complex.components().len(), 1);
    /// assert_eq!(complex.components()[0].faces, 0..24);
    /// ```
    pub fn components(&self) -> &[Component] {
        &self.components
    }

    /// The faces of the complex, component by component.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// assert_eq!(complex.faces().len(), 24);
    /// ```
    pub fn faces(&self) -> &[Arc<ComplexFace>] {
        &self.faces
    }

    /// The edges of the complex.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// // The spokes of the eight caps and the edges between their cells.
    /// assert_eq!(complex.edges().len(), 48);
    /// ```
    pub fn edges(&self) -> &[Arc<ComplexEdge>] {
        &self.edges
    }

    /// The vertices of the complex: the points where faces have a corner.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// // The eight vertices of the cube, the twelve middles of its edges and the six middles of its faces.
    /// assert_eq!(complex.vertices().len(), 26);
    /// ```
    pub fn vertices(&self) -> &[Vec3] {
        &self.vertices
    }

    /// The Euler characteristic of the surface the complex covers: vertices minus edges plus faces, where an edge that is a
    /// ring (a circle) and a face that is periodic in one or both directions (an annulus, a torus) count 0, as the
    /// characteristic of their interiors is.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let complex = cage
    ///     .layout(SubdFaces::Merged)
    ///     .expect("a box has a layout")
    ///     .surface(&cage.positions())
    ///     .expect("a box has a surface");
    /// // A box is a sphere: the surface of its 24 caps has 26 vertices, 48 edges and 24 faces.
    /// assert_eq!(complex.euler_characteristic(), 2);
    /// ```
    pub fn euler_characteristic(&self) -> i64 {
        let periodic = |face: &ComplexFace| {
            let (u, v) = (
                face.surface.u_knots().is_periodic(),
                face.surface.v_knots().is_periodic(),
            );
            u || v
        };
        let faces = self.faces.iter().filter(|face| !periodic(face)).count() as i64;
        let edges = self.edges.iter().filter(|edge| edge.ends.is_some()).count() as i64;
        self.vertices.len() as i64 - edges + faces
    }
}
