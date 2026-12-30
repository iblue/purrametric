//! A subdivision Surface and the local parameter charts of its limit geometry.
//! A parameter is a chart index and a pair of knot coordinates in that chart.

pub mod sharpness;

use crate::{NurbsSurface, Surface, SurfaceEval};
use pm_numerics::{Range, Transform, Vec3, equal_exact};
use sharpness::Sharpness;
use std::sync::Arc;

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
/// Invariant: `edge` is an index of the subdivision joints. `range` is the part of the side that the edge covers, as an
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
/// material then lies on the other side. Established by the subdivision evaluator.
#[derive(Clone, Debug)]
pub struct SubdPatch {
    /// The surface.
    pub surface: Arc<NurbsSurface>,
    /// The key of the face: of its smallest cell.
    pub key: CellKey,
    /// What the face is made of.
    pub kind: FaceKind,
    /// The edges along the four sides, the same for every complex of one layout.
    pub sides: Arc<[Vec<SideEdge>; 4]>,
    /// Whether the normal of the surface is to be reversed.
    pub reversed: bool,
}

/// Connectivity and tags shared by all evaluations of one control cage.
///
/// The layout builder lists each polygon once, in boundary order. The offsets in
/// `start` run from zero to the length of `corners`. All vertex indices address
/// the same dense order as the positions. Element numbers are stable under edits.
#[derive(Debug)]
pub struct ControlMesh {
    /// Offset of each polygon and one past the last.
    pub start: Vec<u32>,
    /// Dense vertex indices around the polygons.
    pub corners: Vec<u32>,
    /// Persistent number of each polygon.
    pub face_numbers: Vec<u32>,
    /// Persistent number of each control vertex.
    pub vertex_numbers: Vec<u32>,
    /// Explicit corner tag per vertex.
    pub fixed: Vec<bool>,
    /// Pairs of control vertices with a crease or a semi-sharp tag.
    pub tags: Vec<([u32; 2], Sharpness)>,
}

/// One evaluated subdivision Surface in cage coordinates.
///
/// The evaluator establishes the correspondence of the control vertices and the
/// polynomial charts. Each smooth joint has two incident chart sides. Trimming
/// restricts the domains used by a Body without changing this definition.
///
/// # Cost
/// One point per control vertex and one shared handle per chart, in addition to
/// the control connectivity, patch coefficients and side lists shared with the evaluator.
#[derive(Debug)]
pub struct SubdSurface {
    /// Connectivity and tags of the defining cage.
    pub cage: Arc<ControlMesh>,
    /// Control vertices in dense order.
    pub positions: Vec<Vec3>,
    /// Local parameterizations ordered by component and cell key.
    pub patches: Vec<Arc<SubdPatch>>,
    /// Pairs of distinct charts incident on a smooth joint. Each pair is ordered
    /// by chart index. The layout stores them sorted without duplicates.
    pub smooth_pairs: Arc<[[u32; 2]]>,
    /// Whether cage polygon boundaries partition the Surface even at smooth joints.
    pub per_cage_face: bool,
}

impl SubdSurface {
    /// Addresses a chart of this Surface in its own knot coordinates.
    ///
    /// # Preconditions
    /// `index` is a chart of this evaluation.
    ///
    /// # Cost
    /// O(1), two shared handles and no allocation.
    pub fn chart(self: &Arc<Self>, index: usize) -> Surface {
        let patch = self
            .patches
            .get(index)
            .expect("a chart index belongs to the subdivision Surface");
        Surface::Subd(SubdChart {
            surface: Arc::clone(self),
            index,
            placement: None,
            net: Arc::clone(&patch.surface),
        })
    }
}

/// A parameter chart of a placed subdivision Surface.
///
/// The chart index and polynomial belong to the same evaluation. The polynomial
/// is in model coordinates and the control cage stays in definition coordinates.
/// Established by [`SubdSurface::chart`] and preserved by similarity transforms.
#[derive(Clone)]
pub struct SubdChart {
    surface: Arc<SubdSurface>,
    index: usize,
    placement: Option<Arc<Transform>>,
    pub(crate) net: Arc<NurbsSurface>,
}

impl SubdChart {
    /// The complete subdivision Surface in definition coordinates.
    pub fn surface(&self) -> &Arc<SubdSurface> {
        &self.surface
    }

    /// The index of this chart in [`SubdSurface::patches`].
    pub fn index(&self) -> usize {
        self.index
    }

    /// The similarity taking control vertices to model coordinates.
    pub fn placement(&self) -> Transform {
        self.placement.as_deref().copied().unwrap_or(Transform::IDENTITY)
    }

    /// The exact polynomial of this chart in model coordinates.
    pub fn net(&self) -> &Arc<NurbsSurface> {
        &self.net
    }

    /// Whether a smooth joint between these charts is internal to the same placed Surface.
    /// The caller establishes incidence and smoothness on the trimmed Body.
    ///
    /// # Cost
    /// O(log J) for J smooth joints, no allocation.
    pub fn continues(&self, other: &Self) -> bool {
        let mut pair = [self.index, other.index].map(|i| u32::try_from(i).expect("chart indices fit the cage layout"));
        pair.sort_unstable();
        Arc::ptr_eq(&self.surface, &other.surface)
            && self.surface.smooth_pairs.binary_search(&pair).is_ok()
            && equal_exact(
                &self.placement(),
                &other.placement(),
                "all charts of an instance receive the identical sequence of stored transforms",
            )
            && (!self.surface.per_cage_face
                || self.surface.patches[self.index].key.face == self.surface.patches[other.index].key.face)
    }

    pub(crate) fn similar(&self, t: &Transform) -> Option<Surface> {
        let Surface::Nurbs(net) = self.net.similar(t)? else {
            unreachable!("the image of a polynomial chart is a polynomial chart")
        };
        Some(Surface::Subd(Self {
            surface: Arc::clone(&self.surface),
            index: self.index,
            placement: Some(Arc::new(self.placement().then(t))),
            net,
        }))
    }
}

impl std::fmt::Debug for SubdChart {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SubdChart")
            .field("index", &self.index)
            .field("key", &self.surface.patches[self.index].key)
            .field("net", &self.net)
            .finish()
    }
}
