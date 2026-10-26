//! Analysis: everything that only reads a world and changes nothing: the tessellation, bounding boxes, polylines of
//! edges, the full check and the drawing of surfaces and worlds for the trace ([`TracedSurface`], [`TracedWorld`]).
//! Together with the feature layer it is the public interface of the kernel.
//!
//! Deviation: what it gives out names the objects by ID in the world it was given, not by name, e.g. a mesh per face
//! with the IDs of the face, its edges and vertices. So it works on a world in the middle of a feature too, whose new
//! edges and vertices have no names yet; whoever holds the index of names resolves them (the session).
//!
//! Threads follow the one pattern of the kernel: per face in parallel, the results joined in a fixed order.
//!
//! The methods are extensions of the handles and the world ([`AnalysisFaceRef`], [`AnalysisEdgeRef`],
//! [`AnalysisVertexRef`], [`AnalysisBodyRef`], [`AnalysisWorld`]), exported in the [`prelude`]. `box` of the
//! documentation is called `bounding_box`, as in the geometry, because `box` is a reserved word of the language.

mod check;
mod mesh;
mod parallel;
mod tessellate;
mod traced;

pub use check::DeepCheckError;
pub use mesh::{FaceMesh, MeshEdge, MeshQuality, MeshVertex, Tessellation};
pub use traced::{TracedSurface, TracedTessellation, TracedWorld};

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, SurfaceEval};
use pm_numerics::{Box3, Transform, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyRef, EdgeRef, FaceRef, VertexRef, World};

/// The extension of [`FaceRef`].
pub trait AnalysisFaceRef {
    /// A conservative box of the face in `frame`: the box of the surface over the (u, v) range of the face, its eight
    /// corners transformed by `frame` and enclosed. It encloses the piece of the surface over the whole rectangle of
    /// the range, more than the face; that is allowed (it need not be tight), and it is deterministic because the box
    /// of a surface is computed from its stored data.
    ///
    /// # Cost
    /// O(lanes of the face) for the range, O(1) for the box of an analytic surface.
    fn bounding_box(self, frame: &Transform) -> Box3;
}

/// The extension of [`EdgeRef`].
pub trait AnalysisEdgeRef {
    /// A conservative box of the curve over [t0, t1] in `frame`, as for a face.
    fn bounding_box(self, frame: &Transform) -> Box3;

    /// Points on the curve of the edge from t0 to t1, so dense that every chord deviates by at most `chord`;
    /// deterministic. For applications that rather ask the kernel than refine themselves at extreme zoom.
    ///
    /// Deviation: a method of the edge instead of a function of the world and the name of the edge, because the
    /// analysis has no index from names to objects; whoever holds the index (the session) resolves the name.
    ///
    /// # Preconditions
    /// `chord` > 0.
    ///
    /// # Cost
    /// O(points) evaluations.
    fn polyline(self, chord: f64) -> Vec<Vec3>;
}

/// The extension of [`VertexRef`].
pub trait AnalysisVertexRef {
    /// The transformed point as a box without extent.
    fn bounding_box(self, frame: &Transform) -> Box3;
}

/// The extension of [`BodyRef`].
pub trait AnalysisBodyRef {
    /// The union of the boxes of its faces.
    ///
    /// # Cost
    /// O(faces of the world) to find its faces, plus a box per face.
    fn bounding_box(self, frame: &Transform) -> Box3;
}

/// The extension of [`World`].
pub trait AnalysisWorld {
    /// The full check of a body, or of the whole world if `body` is empty, with every violation, not only the first:
    ///
    /// - the combinatorial check of the topology at the end of a feature (all names present);
    /// - if that holds: the full Euler–Poincaré formula of every shell, with the genus of every face;
    /// - every edge at least as long as its minimum size (`MIN_FEATURE_FACTOR` times the largest tolerance of the edge
    ///   and its vertices, at least of the linear resolution);
    /// - the geometry within the tolerances: the curve of every lane on its surface at the same parameter as the curve
    ///   of its edge, every vertex at the ends of the curves of its edges and of its lanes, and the curves of every
    ///   loop chained in the parameter plane (no jump by a period between two lanes).
    ///
    /// Not yet checked are the width and the waist of faces against their minimum size (they need a measure of the
    /// inscribed width) and the contact edges of blend faces (blend faces join with the blend).
    ///
    /// # Cost
    /// O(objects of the world) for the topology, plus a few evaluations per span of every edge of the body.
    fn deep_check(&self, body: Option<BodyId>) -> Vec<DeepCheckError>;
}

/// The smallest box in `frame` around the eight corners of `b`.
fn transformed(b: Box3, frame: &Transform) -> Box3 {
    if b.is_empty() {
        return b;
    }
    let mut out = Box3::empty();
    for k in 0..8 {
        let pick = |bit: usize, lo: f64, hi: f64| if k & bit == 0 { lo } else { hi };
        let corner = Vec3::new(
            pick(1, b.min.x, b.max.x),
            pick(2, b.min.y, b.max.y),
            pick(4, b.min.z, b.max.z),
        );
        out = out.union(&Box3::from_point(frame.apply_point(corner)));
    }
    out
}

impl AnalysisFaceRef for FaceRef<'_> {
    fn bounding_box(self, frame: &Transform) -> Box3 {
        transformed(self.surface().bounding_box(self.uv_box()), frame)
    }
}

impl AnalysisEdgeRef for EdgeRef<'_> {
    fn bounding_box(self, frame: &Transform) -> Box3 {
        transformed(self.curve().bounding_box(self.t0(), self.t1()), frame)
    }

    fn polyline(self, chord: f64) -> Vec<Vec3> {
        let curve = self.curve();
        curve
            .sample(self.t0(), self.t1(), chord, None)
            .into_iter()
            .map(|t| curve.eval(t))
            .collect()
    }
}

impl AnalysisVertexRef for VertexRef<'_> {
    fn bounding_box(self, frame: &Transform) -> Box3 {
        Box3::from_point(frame.apply_point(self.point()))
    }
}

impl AnalysisBodyRef for BodyRef<'_> {
    fn bounding_box(self, frame: &Transform) -> Box3 {
        self.faces().fold(Box3::empty(), |b, f| b.union(&f.bounding_box(frame)))
    }
}

impl AnalysisWorld for World {
    fn deep_check(&self, body: Option<BodyId>) -> Vec<DeepCheckError> {
        check::deep_check(self, body)
    }
}

/// The extensions of this layer, to import with `use pm_analysis::prelude::*`.
pub mod prelude {
    pub use crate::{AnalysisBodyRef, AnalysisEdgeRef, AnalysisFaceRef, AnalysisVertexRef, AnalysisWorld};
}

#[cfg(test)]
mod tests;
