//! The evaluated subdivision Surface of a cage, its joint Curves and their incidence with the charts.

use std::ops::Range as IndexRange;
use std::sync::Arc;

use pm_geometry::{NurbsCurve, SubdSurface};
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

pub use pm_geometry::subd::{CapVertex, CellKey, FaceKind, SideEdge, SubdPatch as ComplexFace};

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
    /// Shared subdivision definition, including the control cage and the local charts.
    pub surface: Arc<SubdSurface>,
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
        &self.surface.patches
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
        let faces = self.faces().iter().filter(|face| !periodic(face)).count() as i64;
        let edges = self.edges.iter().filter(|edge| edge.ends.is_some()).count() as i64;
        self.vertices.len() as i64 - edges + faces
    }
}
