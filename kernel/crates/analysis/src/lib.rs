//! Analysis: everything that only reads a world and changes nothing: the tessellation, the closed mesh of the
//! boundary of a solid joined from it ([`BodyMesh`]), bounding boxes, polylines of edges, the mass properties, the area
//! and the area sensitivity of bodies, the full check and the drawing of surfaces and worlds for the trace
//! ([`TracedSurface`], [`TracedWorld`]).
//! Together with the feature layer it is the public interface of the kernel.
//!
//! What it gives out names the objects by ID in the world it was given, not by name, e.g. a mesh per face with the
//! IDs of the face, its edges and vertices, so it also works on a world in the middle of a feature; whoever holds the
//! index of names (the session) resolves them.
//!
//! Threads follow the one pattern of the kernel: per face in parallel, the results joined in a fixed order.
//!
//! The methods are extensions of the handles and the world ([`AnalysisFaceRef`], [`AnalysisEdgeRef`],
//! [`AnalysisVertexRef`], [`AnalysisBodyRef`], [`AnalysisWorld`]), exported in the [`prelude`]. `box` of the
//! documentation is called `bounding_box`, as in the geometry, because `box` is a reserved word of the language.

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod body_mesh;
mod check;
mod columns;
mod continuity;
mod curvature;
mod distance;
mod face_maps;
mod inquiry;
mod mass;
mod mesh;
mod model_face;
mod nearest;
mod surface_curvature;
mod tessellate;
mod traced;
mod value_lattice;

pub use body_mesh::{BodyMesh, BodyMeshError};
pub use check::DeepCheckError;
pub use continuity::{
    CONTINUITY_BESIDE_SHARE, CONTINUITY_CORNER_FACTOR, CONTINUITY_NEAR_SMOOTH_ANGLE, CONTINUITY_NEAR_SMOOTH_PROBES,
    CONTINUITY_REFINEMENT, CONTINUITY_WARN_FACTOR, ContinuitySample, ContinuityStatus, EdgeContinuity, EdgeKind,
    JointMismatch, MissedOrder, OpenJoint, Worst,
};
pub use distance::{DISTANCE_MAX_PAIRS, Distance, Element};
pub use face_maps::{CURVATURE_MAP_TOLERANCE, CurvatureMap, CurvatureScale, NORMAL_MAP_TOLERANCE, NormalMap};
pub use inquiry::{PairMeasure, Shape};
pub use mass::{BodyMeasure, MassProperties, MeasureError};
pub use mesh::{BoundaryMesh, FaceMesh, MeshEdge, MeshQuality, MeshVertex, Tessellation};
pub use model_face::AnalysisModelFace;
pub use nearest::NearestPoint;
pub use surface_curvature::{
    CURVATURE_FLAT, CURVATURE_PERCENTILES, CURVATURE_POLE_ATTEMPTS, CURVATURE_POLE_STEP,
    CURVATURE_RANGE_WITHOUT_CURVATURE, CurvatureQuantity, CurvatureRanges, PointCurvature, RADIUS_RANGE_OF_ONE_RADIUS,
    RADIUS_RANGE_WITHOUT_CURVATURE, weighted_percentile,
};
pub use tessellate::{FINEST_BOUNDARY_CHORD, finer_boundary_chord};
pub use traced::{TracedSurface, TracedTessellation, TracedWorld};
pub use value_lattice::{LATTICE_LEVELS, LATTICE_MAX_VALUES, Meshed, ValueLattice, lattice_nodes};

use pm_geometric_algorithms::IntersectionError;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CombTooth, Continuity, ContinuityTolerances, ParameterAxis};
use pm_numerics::{Box3, QuadratureTarget, SolveError, Transform, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyRef, EdgeId, EdgeRef, FaceId, FaceRef, LaneRef, VertexRef, World};

/// The extension of [`FaceRef`].
pub trait AnalysisFaceRef {
    /// What keeps the loops of the face from bounding a region: a loop that lies on another loop of it
    /// ([`DeepCheckError::LoopsCoincide`]), two lanes that cross in it ([`DeepCheckError::LoopsCross`]) and an edge
    /// that crosses itself in it ([`DeepCheckError::EdgeCrossesItself`]), or a crossing that is not decided
    /// ([`DeepCheckError::CrossingUndecided`]); at most one of each of the three questions. Empty for a face whose
    /// loops bound a region. The check of an operation that built the loops of a face from places along them and has
    /// not looked between the places, before the feature checks the whole body ([`AnalysisWorld::deep_check`]).
    ///
    /// # Preconditions
    /// The topology of the face is consistent ([`World::check_topology`]).
    ///
    /// # Cost
    /// A sweep of the lanes of the face by the boxes of their edges, O(lanes · log lanes); per pair of different
    /// loops whose boxes meet the distance of the two edges, and per pair of edges whose boxes meet an intersection
    /// of their curves, which the cones of their tangents spare the pairs that follow each other in a loop; per edge
    /// without a closed form [`pm_face_algorithms::FaceAlgorithmsEdgeRef::self_crossings`]. Nothing beyond the sweep on
    /// a face whose edges lie apart and have a closed form.
    fn loop_crossings(self) -> Vec<DeepCheckError>;

    /// A conservative box of the face in `frame`: its box in space ([`OrientedFaceRef::space_box`]), the eight
    /// corners transformed by `frame` and enclosed. It need not be tight.
    ///
    /// # Cost
    /// O(lanes of the face) for the range, O(1) for the box of an analytic surface.
    fn bounding_box(self, frame: &Transform) -> Box3;

    /// The mesh of the face at `quality`, as [`Tessellation`] meshes it among all faces of the world, e.g. to inspect
    /// the mesh of one face without meshing those of other bodies. The face is tessellated with the faces of its body:
    /// the samples of an edge are those its curve and all its faces ask for, and what a face asks of an edge is known
    /// only once it is tessellated (no edge joins two bodies).
    ///
    /// # Preconditions
    /// As for [`Tessellation::new`]: the loops of the faces of its body are closed.
    ///
    /// # Cost
    /// The tessellation of every face of its body, per face O(points · log points). For several faces
    /// [`AnalysisWorld::meshes`] tessellates their bodies once for all of them.
    fn mesh(self, quality: MeshQuality) -> FaceMesh;

    /// The normal of the face, out of its material, at the middle in (u, v) of every side of every triangle of a mesh
    /// given by the parameters `uvs` of its corners and its `triangles`: three per triangle in the order of its sides
    /// (corner 0 to 1, 1 to 2, 2 to 0), as [`FaceMesh::side_normals`] has them for the meshes of the tessellation,
    /// e.g. for a mesh of the face cut into pieces.
    ///
    /// # Preconditions
    /// Every index of `triangles` is below the length of `uvs`; their parameters lie in the domain of the surface.
    ///
    /// # Cost
    /// One normal per side, three per triangle (the tessellation evaluates an inner side once for both of its
    /// triangles).
    fn side_normals(self, uvs: &[Vec2], triangles: &[u32]) -> Vec<Vec3>;

    /// The area of the face, to the accuracy of a measurement relative to its box ([`pm_numerics::MEASURE_ACCURACY`]
    /// times L², L the diagonal of the box of its edges), integrated as [`AnalysisBodyRef::area`] integrates every
    /// face.
    ///
    /// # Preconditions
    /// The face is valid (its loops are closed).
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the quadrature does not reach the accuracy.
    ///
    /// # Cost
    /// The triangulation of the face and the quadrature over its triangles and sides, as for one face of
    /// [`AnalysisBodyRef::area`].
    fn area(self) -> Result<f64, SolveError>;

    /// The area of the face and the centroid of that area, ∫ p dA / ∫ dA: the middle of the face, which need not lie
    /// on it (that of a whole cylinder lies on its axis, that of a plane face in its plane). Both to the accuracy of
    /// a measurement relative to the box of the face ([`pm_numerics::MEASURE_ACCURACY`] times L² for the area and
    /// for each moment in units of L, L the diagonal of the box of its edges), integrated as
    /// [`AnalysisFaceRef::area`] integrates the area.
    ///
    /// # Preconditions
    /// The face is valid (its loops are closed) and has an area.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the quadrature does not reach the accuracy.
    ///
    /// # Cost
    /// That of [`AnalysisFaceRef::area`], with four numbers per node of the quadrature instead of one.
    fn area_centroid(self) -> Result<(f64, Vec3), SolveError>;

    /// The principal curvatures of the face at (u, v) with their directions, signed for the face: positive where it
    /// bulges out of its material (a sphere seen from outside +1/r). Where the surface has no curvature at (u, v) (a
    /// pole), that of a point moved towards the middle of the range of the face by [`CURVATURE_POLE_STEP`] of the way,
    /// tenfold further up to [`CURVATURE_POLE_ATTEMPTS`] times; none if every such point is singular too.
    ///
    /// # Preconditions
    /// `uv` lies in the domain of the surface.
    ///
    /// # Cost
    /// One evaluation of the second derivatives; at a pole also the box of the range of the face
    /// ([`OrientedFaceRef::uv_box`]) and one evaluation per step off it.
    fn curvature_at(self, uv: Vec2) -> Option<PointCurvature>;

    /// The principal curvatures (k1, k2) of the face at every point of `mesh`, in the order of its points, as
    /// [`AnalysisFaceRef::curvature_at`] gives them at their (u, v); a point without curvature counts as flat (0, 0).
    ///
    /// # Preconditions
    /// `mesh` is a mesh of this face.
    ///
    /// # Cost
    /// That of [`AnalysisFaceRef::curvature_at`] per point.
    fn mesh_curvatures(self, mesh: &FaceMesh) -> Vec<[f64; 2]>;

    /// The point of the surface of the face over its range nearest to `p` ([`GeometricAlgorithmsSurface::project`])
    /// and the curvature there ([`AnalysisFaceRef::curvature_at`]), e.g. under the pointer; none where the surface is
    /// singular all around that point.
    ///
    /// # Cost
    /// A projection onto the surface and one evaluation of its second derivatives.
    fn curvature_near(self, p: Vec3) -> Option<(Vec3, PointCurvature)>;

    /// The curvature combs of the parameter lines of the face: per axis in `axes` (a u line runs along u at a fixed
    /// v) `lines` lines spread evenly over the range of the face across them, at the middles of `lines` equal strips;
    /// of each line the pieces inside the face (between the places where it meets the boundary), each combed by
    /// [`pm_geometry::Curve::comb`] as the curve on the surface, with its share of `density` teeth by its length in
    /// the parameter.
    ///
    /// # Parameters
    /// - `axes`: the directions of the lines.
    /// - `lines`: the number of lines per direction, at least 1.
    /// - `density`: the teeth per line, at least 1.
    ///
    /// # Returns
    /// The runs of teeth of all pieces, in the order of the axes, the lines and the pieces along them.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the crossings of a line with the boundary cannot be found.
    ///
    /// # Cost
    /// Per line its crossings with the boundary ([`FaceAlgorithmsFaceRef::crossings`]) and a classification per piece;
    /// per tooth one evaluation of the curve on the surface with second derivatives.
    fn isoline_combs(
        self,
        axes: &[ParameterAxis],
        lines: usize,
        density: usize,
    ) -> Result<Vec<Vec<CombTooth>>, IntersectionError>;
}

/// The extension of [`LaneRef`].
pub trait AnalysisLaneRef {
    /// How far the face of this lane is from continuing the face of `target`, a lane of another edge that runs beside
    /// this one (two sheets that meet without sharing an edge): per level the largest mismatch over the samples of this
    /// edge, each against the point of the edge of `target` nearest to it. The faces may face either way: which side
    /// of `target` continues this one follows from the senses of the two lanes.
    ///
    /// # Parameters
    /// - `segments`: the samples lie at `segments` + 1 places at equal steps of the parameter, the ends among them.
    ///
    /// # Preconditions
    /// `segments` ≥ 1.
    ///
    /// # Cost
    /// The boxes of the two faces, and per sample a projection onto the curve of `target` and the derivatives of both
    /// surfaces up to the third order.
    fn joint_mismatch_to(self, target: LaneRef<'_>, segments: usize) -> JointMismatch;
}

impl AnalysisLaneRef for LaneRef<'_> {
    fn joint_mismatch_to(self, target: LaneRef<'_>, segments: usize) -> JointMismatch {
        continuity::joint_mismatch_to(self, target, segments)
    }
}

/// The extension of [`EdgeRef`].
pub trait AnalysisEdgeRef {
    /// A conservative box of the curve over [t0, t1] in `frame`, as for a face.
    fn bounding_box(self, frame: &Transform) -> Box3;

    /// Points on the curve of the edge from t0 to t1, so dense that every chord deviates by at most `chord`;
    /// deterministic. For applications that rather ask the kernel than refine themselves at extreme zoom.
    ///
    /// # Preconditions
    /// `chord` > 0.
    ///
    /// # Cost
    /// O(points) evaluations.
    fn polyline(self, chord: f64) -> Vec<Vec3>;

    /// The parameters, ascending from t0 to t1, at which the meshes of its faces at `quality` sample the edge, so
    /// that the meshes meet at it, as [`Tessellation::samples`] gives them: those of its curve at the chord and the
    /// angle of the quality, and the halvings its faces ask for, each the middle of two neighbouring samples. A face
    /// whose loops lie closer to each other than the chord asks for a finer chord. An edge without faces is sampled
    /// at the chord of `quality`.
    ///
    /// # Preconditions
    /// As for [`AnalysisFaceRef::mesh`], for the faces of the body of the edge.
    ///
    /// # Cost
    /// O(samples) evaluations, and per vertex and other edge there a projection per sample up to the first one off
    /// it; with faces the tessellation of every face of its body.
    fn samples(self, quality: MeshQuality) -> Vec<f64>;

    /// The largest distance of the curve of a lane, on its surface, from the curve of the edge at the same parameter
    /// over [t0, t1]: what the tolerance of the edge must cover (the full check compares the two). 0 for an edge
    /// without lanes.
    ///
    /// # Cost
    /// Per lane a few evaluations per span of the edge.
    fn deviation(self) -> f64;

    /// The length of the edge if it lies below its minimum size, [`pm_numerics::MIN_FEATURE_FACTOR`] times the largest
    /// tolerance of the edge and its vertices ([`EdgeRef::largest_tolerance`]), as the full check judges it
    /// ([`DeepCheckError::EdgeTooShort`]); none for an edge that meets it.
    ///
    /// # Returns
    /// The length of the edge where it is shorter than its minimum size; none where it is at least that long.
    ///
    /// # Cost
    /// Two or three evaluations of the curve where a chord proves the edge long enough; otherwise its length.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::{LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec3};
    /// use pm_topology::World;
    ///
    /// // Two edges on one line from the origin: half as long as the smallest edge at the linear resolution, and twice.
    /// let minimum = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;
    /// let mut world = World::new();
    /// let mut edge_of = |length: f64| {
    ///     let start = world.add_vertex(Vec3::ZERO, None, None);
    ///     let end = world.add_vertex(Vec3::new(length, 0.0, 0.0), None, None);
    ///     let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    ///     world.add_edge(line, 0.0, length, Some(start), Some(end), None, None)
    /// };
    /// let (short, long) = (edge_of(minimum / 2.0), edge_of(2.0 * minimum));
    /// assert_eq!(world.edge(short).below_minimum_size(), Some(minimum / 2.0));
    /// assert_eq!(world.edge(long).below_minimum_size(), None);
    /// ```
    fn below_minimum_size(self) -> Option<f64>;

    /// The largest tolerance the edge and its vertices may have: [`pm_numerics::MAX_LOCAL_TOL`], and for a shorter edge
    /// the one whose minimum size is its length ([`Self::below_minimum_size`]). The tolerances it has do not count.
    ///
    /// # Cost
    /// Two or three evaluations of the curve where a chord proves the edge long enough for every tolerance; otherwise
    /// its length.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Curve, Line};
    /// use pm_numerics::{MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Vec3};
    /// use pm_topology::World;
    ///
    /// // An edge as long as the minimum size at half of the largest local tolerance, and one of 1 mm.
    /// let mut world = World::new();
    /// let mut edge_of = |length: f64| {
    ///     let start = world.add_vertex(Vec3::ZERO, None, None);
    ///     let end = world.add_vertex(Vec3::new(length, 0.0, 0.0), None, None);
    ///     let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    ///     world.add_edge(line, 0.0, length, Some(start), Some(end), None, None)
    /// };
    /// let (short, long) = (edge_of(MIN_FEATURE_FACTOR * MAX_LOCAL_TOL / 2.0), edge_of(1.0));
    /// assert_eq!(world.edge(short).largest_tolerance_borne(), MAX_LOCAL_TOL / 2.0);
    /// assert_eq!(world.edge(long).largest_tolerance_borne(), MAX_LOCAL_TOL);
    /// ```
    fn largest_tolerance_borne(self) -> f64;

    /// Whether the edge joins two faces whose normals come within [`CONTINUITY_NEAR_SMOOTH_ANGLE`] of each other at
    /// one of [`CONTINUITY_NEAR_SMOOTH_PROBES`] probes along it, or that are stored as joining smoothly: the edges a
    /// judgement of continuity over a whole body takes. False for an edge with one face and for a slit.
    ///
    /// # Cost
    /// Two normals per probe.
    fn joins_near_smoothly(self) -> bool;

    /// The orders from G1 up to `required` at which the two faces of the edge miss the kernel's tolerance of
    /// continuity, each with its largest mismatch over the samples; none where every order up to `required` holds. The
    /// rule is one for all orders: the mismatch of order k times lever^k / k!, the gap it makes over the lever, within
    /// the tolerance of the edge ([`pm_numerics::agrees_to_order_within`]); the lever is the diagonal of the box of
    /// the two faces, as for [`pm_face_algorithms::FaceAlgorithmsEdgeRef::joins_smoothly_along`]. The mismatch of G1
    /// is the angle between the normals, of G2 the difference of the normal curvatures across (1/mm), of G3 the sum
    /// of the rates of curvature into each face (1/mm², a path across runs out of one face into the other). A sample
    /// without curvatures (a pole) misses G2 and G3. G0 is the gap, which the tolerance of the edge covers and the full
    /// check judges, not this. Unlike [`AnalysisWorld::continuity`], which judges against the tolerances the user
    /// sets, this is the kernel's own measure: what an operation that promises an order asks of its result.
    ///
    /// # Parameters
    /// - `required`: the highest order judged.
    /// - `segments`: the samples lie at `segments` + 1 places at equal steps of the parameter, the ends among them.
    ///
    /// # Returns
    /// The orders missed, the lowest first; none also for an edge without two lanes, which is not judged.
    ///
    /// # Preconditions
    /// `segments` ≥ 1.
    ///
    /// # Cost
    /// The boxes of the two faces, and per sample both normals; for G2 and G3 the derivatives of both surfaces up to
    /// the third order besides.
    fn missed_continuity(self, required: Continuity, segments: usize) -> Vec<MissedOrder>;

    /// How far the two faces of the edge are from continuing each other: per level the largest mismatch over the
    /// samples of [`AnalysisEdgeRef::missed_continuity`], which judges them. None for an edge without two lanes.
    ///
    /// # Preconditions
    /// `segments` ≥ 1.
    ///
    /// # Cost
    /// As for [`AnalysisEdgeRef::missed_continuity`] up to G3.
    fn joint_mismatch(self, segments: usize) -> Option<JointMismatch>;

    /// The place of the edge at which its two faces turn most against each other: its parameter and the angle between the
    /// normals there, in rad from 0 to π, over the samples of [`AnalysisEdgeRef::missed_continuity`]; the first of
    /// equal ones. None for an edge without two lanes.
    ///
    /// # Preconditions
    /// `segments` ≥ 1.
    ///
    /// # Cost
    /// Per sample both normals.
    fn sharpest_place(self, segments: usize) -> Option<(f64, f64)>;

    /// The curvature comb of the curve of the edge over its range ([`pm_geometry::Curve::comb`]): about `density`
    /// teeth, one run per span.
    ///
    /// # Preconditions
    /// `density` ≥ 1; the range of the edge is not empty.
    ///
    /// # Cost
    /// As [`pm_geometry::Curve::comb`].
    fn comb(self, density: usize) -> Vec<Vec<CombTooth>>;
}

/// The extension of [`VertexRef`].
pub trait AnalysisVertexRef {
    /// The transformed point as a box without extent.
    fn bounding_box(self, frame: &Transform) -> Box3;

    /// The largest distance of the vertex from the ends of the curves of its edges and of their lanes that lie at it:
    /// what the tolerance of the vertex must cover (the full check compares the two). 0 for a vertex without edges.
    ///
    /// # Cost
    /// Two evaluations per edge and lane at the vertex.
    fn deviation(self) -> f64;
}

/// The extension of [`BodyRef`].
pub trait AnalysisBodyRef {
    /// The union of the boxes of its faces.
    ///
    /// # Cost
    /// O(faces of the world) to find its faces, plus a box per face.
    fn bounding_box(self, frame: &Transform) -> Box3;

    /// The volume, the centroid and the inertia tensor about the centroid (density 1) of a solid, by the divergence
    /// theorem over its faces: per face over the triangulation of its region in the parameter plane on the exact
    /// surface, corrected at every side on a lane to the curve of the lane, so that the result does not depend on how
    /// the boundary is sampled. `target` bounds the error of the volume, in mm³; the integrals of the centroid and
    /// the inertia are bounded alike in units of the box of the body (relative to its centre, lengths divided by its
    /// diagonal L), so the centroid is good to about L · target / volume.
    ///
    /// # Preconditions
    /// The body is a valid solid (its full check is empty); `target` > 0 and finite.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the quadrature of a triangle or a side needs more pieces than it may use
    /// (a target near the rounding of the coordinates).
    ///
    /// # Cost
    /// Per face the triangulation of its sampled boundary; per triangle and per side on a lane at least 49
    /// evaluations of the surface with its first derivatives (225 where the integrand is not nearly polynomial over
    /// it), more where the quadrature subdivides. The faces in parallel.
    fn mass_properties(self, target: f64) -> Result<MassProperties, SolveError>;

    /// The area of the faces of a sheet or a solid, as for [`AnalysisBodyRef::mass_properties`]; `target` bounds
    /// its error, in mm².
    ///
    /// # Preconditions
    /// The body is valid; `target` > 0 and finite.
    ///
    /// # Errors
    /// As for [`AnalysisBodyRef::mass_properties`].
    ///
    /// # Cost
    /// As for [`AnalysisBodyRef::mass_properties`].
    fn area(self, target: f64) -> Result<f64, SolveError>;

    /// The area of every face of the body, by ID, as [`AnalysisBodyRef::area`] measures them: their sum is that area
    /// with the same `target`, e.g. for whoever compares the area per kind of surface.
    ///
    /// # Preconditions
    /// As for [`AnalysisBodyRef::area`].
    ///
    /// # Errors
    /// As for [`AnalysisBodyRef::area`].
    ///
    /// # Cost
    /// As for [`AnalysisBodyRef::area`].
    fn face_areas(self, target: f64) -> Result<Vec<(FaceId, f64)>, SolveError>;

    /// The area and the mass properties of a solid together, the values of [`AnalysisBodyRef::area`] with
    /// `area_target` and [`AnalysisBodyRef::mass_properties`] with `mass_target`, each within its target: both
    /// integrals in one quadrature over one triangulation per face, whose pieces are refined until both meet their
    /// targets, e.g. for whoever measures every body of a part.
    ///
    /// # Preconditions
    /// As for both.
    ///
    /// # Errors
    /// As for both.
    ///
    /// # Cost
    /// One triangulation of every face, one pass of parallel threads, and one quadrature per face with one evaluation
    /// of the first derivatives per node for both: about what the costlier of the two costs alone.
    fn area_and_mass_properties(self, area_target: f64, mass_target: f64) -> Result<(f64, MassProperties), SolveError>;

    /// The area of the body and, for a solid, its mass properties, each to the accuracy of a measurement relative to
    /// the box of the body ([`pm_numerics::MEASURE_ACCURACY`]: the area to that times L², the volume to that times L³,
    /// L the diagonal of the box): what an application shows as the measures of a body, and what a test compares.
    /// The values are those of [`AnalysisBodyRef::area`] and [`AnalysisBodyRef::mass_properties`] with these targets.
    ///
    /// # Returns
    /// The area, and the mass properties for density 1 of a solid; a sheet has an area only.
    ///
    /// # Preconditions
    /// The body is valid (its full check is empty).
    ///
    /// # Errors
    /// [`MeasureError::Area`] if the area does not converge to its target, [`MeasureError::MassProperties`] if the
    /// area does and the mass properties do not.
    ///
    /// # Cost
    /// As [`AnalysisBodyRef::area_and_mass_properties`] for a solid and [`AnalysisBodyRef::area`] for a sheet; a
    /// second pass for the area alone only where the first does not converge.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Circle, Curve, Cylinder, Frame, Line2, PCurve, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // A sheet of one face, the mantle of a cylinder of radius 1 between its rings at z = 0 and z = 2: an area
    /// // of 2π · 1 · 2, and no mass.
    /// let name = |n| Name::numbered(None, Token::Extrude, n);
    /// let frame = |z: f64| Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).expect("not parallel");
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Sheet, name(1));
    /// let shell = world.add_shell(body);
    /// let ring = |world: &mut World, z: f64, direction, n| {
    ///     let circle = Curve::Circle(Circle::new(frame(z), 1.0));
    ///     let edge = world.add_edge(circle, 0.0, TAU, None, None, None, Some(name(n)));
    ///     let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.0, z), Vec2::new(1.0, 0.0)));
    ///     LoopSpec { lanes: vec![LaneSpec { edge, direction, pcurve }] }
    /// };
    /// let loops = vec![ring(&mut world, 0.0, Direction::Along, 3), ring(&mut world, 2.0, Direction::Against, 4)];
    /// let mantle = Surface::Cylinder(Cylinder::new(frame(0.0), 1.0));
    /// world.add_face(shell, mantle, Facing::Outward, name(2), None, loops);
    ///
    /// let measured = world.body(body).measure().expect("converges");
    /// assert!((measured.area - 2.0 * TAU).abs() < 1e-8);
    /// assert_eq!(measured.mass, None);
    /// ```
    fn measure(self) -> Result<BodyMeasure, MeasureError>;

    /// The area sensitivity S = ∫ √(2·(κ₁² + κ₂²)) dA over the faces + ∫ θ ds along the edges, in mm: κ₁, κ₂ the
    /// principal curvatures of a face, θ the angle between the normals of the two faces of an edge. It bounds how fast
    /// the area changes when the boundary moves: a shape whose boundary lies along the normals within d of this one's
    /// has an area within d · S of its area, to first order in d (see the module `curvature`). `target` bounds the
    /// error: an absolute bound in mm, or a share of S ([`QuadratureTarget::relative_or_absolute`]), which S, a bound
    /// that scales a tolerance, usually needs.
    ///
    /// Comparing the area of a body with that of a shape known only within a distance (an export whose
    /// surfaces approximate the exact ones) needs a tolerance by that distance, which the area alone does not give.
    ///
    /// # Preconditions
    /// The body is valid.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if the quadrature of a triangle, a side or an edge needs more pieces than it may
    /// use.
    ///
    /// # Cost
    /// As for [`AnalysisBodyRef::area`] with second derivatives, plus per edge between two faces an adaptive
    /// quadrature along its curve.
    fn area_sensitivity(self, target: QuadratureTarget) -> Result<f64, SolveError>;
}

/// The extension of [`World`].
pub trait AnalysisWorld {
    /// The full check of a body, or of the whole world if `body` is empty, with every violation, not only the first:
    ///
    /// - the combinatorial check of the topology at the end of a feature (all names present);
    /// - if that holds: the full Euler–Poincaré formula of every shell, with the genus of every face;
    /// - every edge at least as long as its minimum size (`MIN_FEATURE_FACTOR` times the largest tolerance of the edge
    ///   and its vertices, at least of the linear resolution);
    /// - every edge on a closed curve over at most one period of it ([`DeepCheckError::EdgeBeyondPeriod`]);
    /// - the geometry within the tolerances: the curve of every lane on its surface at the same parameter as the curve
    ///   of its edge, every vertex at the ends of the curves of its edges and of its lanes, and the curves of every
    ///   loop chained in the parameter plane (no jump by a period between two lanes);
    /// - the loops of every face bound a region: no edge of one loop lies on an edge of another
    ///   ([`DeepCheckError::LoopsCoincide`]), and no two lanes cross at one place of the face away from their vertices
    ///   ([`DeepCheckError::LoopsCross`]);
    /// - if all of that holds: no body touches or passes through itself where its topology does not join it
    ///   ([`DeepCheckError::MeetsItself`]).
    ///
    /// Not yet checked are the width and the waist of faces against their minimum size (they need a measure of the
    /// inscribed width), loops that touch off a vertex they share, and the contact edges of blend faces (blend faces
    /// join with the blend).
    ///
    /// # Cost
    /// O(objects of the world) for the topology, plus a few evaluations per span of every edge of the body, and per
    /// face an intersection of the curves of every two of its edges whose boxes meet, at least of the edges that follow
    /// each other in a loop; and per body [`FaceAlgorithmsBodyRef::self_contacts_of`] for all of its faces.
    fn deep_check(&self, body: Option<BodyId>) -> Vec<DeepCheckError>;

    /// The full check ([`AnalysisWorld::deep_check`]) of a body, or of the whole world if `body` is empty, after
    /// `previous`, an earlier version of this world whose objects passed it: the topology of the world and the full
    /// Euler–Poincaré formula of every shell of the bodies as there, and the checks of single edges, vertices, loops
    /// and faces only where the object or a stored object that its check reads differs from `previous`, as the arenas
    /// tell. Every other check would read what it read in `previous` and find what it found there. The check at the
    /// end of a feature, whose input is such a version.
    ///
    /// A violation in an object of `previous` that this world did not change is not reported again; the full check
    /// reports it.
    ///
    /// # Parameters
    /// - `previous`: the version before the change, e.g. the input of a feature.
    /// - `body`: the body to check, or empty for every body.
    ///
    /// # Returns
    /// The findings of [`AnalysisWorld::deep_check`] on this world, in its order, if every object of `previous` passed
    /// the checks of single objects; otherwise without those of the objects that did not change.
    ///
    /// # Preconditions
    /// `previous` belongs to the family of this world, which is a later version of it.
    ///
    /// # Cost
    /// O(objects of the world) for the topology, a pass over the loops of the shells of the bodies for their genus,
    /// the diff of the arenas (O(changed leaves), independent of the size of the world), plus a few evaluations per
    /// span of every edge whose check is repeated, and per face whose check is repeated an intersection of the curves
    /// of every two of its edges whose boxes meet.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_analysis::DeepCheckError;
    /// use pm_analysis::prelude::*;
    /// use pm_geometry::{Circle, Curve, Cylinder, Frame, Line2, PCurve, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // The mantle of a cylinder of radius 1 between its rings at z = 0 and z = 2, as a sheet.
    /// let name = |n| Name::numbered(None, Token::Extrude, n);
    /// let frame = |z: f64| Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).expect("not parallel");
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Sheet, name(1));
    /// let shell = world.add_shell(body);
    /// let mut rings = Vec::new();
    /// let mut loops = Vec::new();
    /// for (z, direction, n) in [(0.0, Direction::Along, 3), (2.0, Direction::Against, 4)] {
    ///     let circle = Curve::Circle(Circle::new(frame(z), 1.0));
    ///     let edge = world.add_edge(circle, 0.0, TAU, None, None, None, Some(name(n)));
    ///     let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.0, z), Vec2::new(1.0, 0.0)));
    ///     rings.push(edge);
    ///     loops.push(LoopSpec { lanes: vec![LaneSpec { edge, direction, pcurve }] });
    /// }
    /// let mantle = Surface::Cylinder(Cylinder::new(frame(0.0), 1.0));
    /// world.add_face(shell, mantle, Facing::Outward, name(2), None, loops);
    /// let previous = world.clone();
    /// assert_eq!(world.deep_check_since(&previous, Some(body)), vec![]);
    ///
    /// // The upper ring moved up by 0.1 off the mantle, where its lane still lies: the check of that ring is
    /// // repeated and finds it off its tolerance, as the full check does.
    /// world.edge_mut(rings[1]).set_curve(Curve::Circle(Circle::new(frame(2.1), 1.0)));
    /// let found = world.deep_check_since(&previous, Some(body));
    /// assert!(matches!(found[..], [DeepCheckError::EdgeOffTolerance { edge, .. }] if edge == rings[1]));
    /// assert_eq!(found, world.deep_check(Some(body)));
    /// ```
    fn deep_check_since(&self, previous: &World, body: Option<BodyId>) -> Vec<DeepCheckError>;

    /// The part of the full check ([`AnalysisWorld::deep_check`]) that looks at the geometry of faces, for `faces`
    /// alone: every edge of them at least as long as its minimum size, the curve of every lane on its surface at the
    /// same parameter as the curve of its edge, every vertex at the ends of the curves of its edges and of its lanes,
    /// the curves of every loop chained in the parameter plane, no loop of a face on another loop of it, and no two
    /// lanes of a face that cross in it. Without the topology of the world, the names and the formula of
    /// Euler–Poincaré, which are not those of single faces. The check of an operation that changed these faces and
    /// refuses a result that is no valid face, before the feature checks the whole body.
    ///
    /// # Preconditions
    /// The faces live in this world, and its topology is consistent ([`World::check_topology`]).
    ///
    /// # Cost
    /// A few evaluations per span of every edge of the faces, and per face an intersection of the curves of every two
    /// of its edges whose boxes meet.
    fn check_faces(&self, faces: &[FaceId]) -> Vec<DeepCheckError>;

    /// The faces of a body, or of the whole world if `body` is empty, whose surface folds over itself inside them
    /// ([`DeepCheckError::FaceFolds`]), in the order of their IDs. A face on an analytic surface never does; one on an
    /// offset surface does where its distance has reached a centre of curvature of its base.
    ///
    /// A check of the faces of the result that the full check leaves out for its cost, since the full check
    /// runs at the end of every feature; the tests of parts ask it of every body they measure. A fold that collapses
    /// to a point (a rotation whose cross section crosses its axis, where every edge through that place meets in one
    /// point) is not found: the place of the fold is no point inside the face there.
    ///
    /// # Cost
    /// Per face on a surface that can fold ([`pm_geometry::Surface::can_fold`]) the cells of its (u, v) range down to
    /// where each is known to be regular, its normal cone narrower than a quarter turn or, on an offset surface, all of
    /// it clear of the centres of curvature of the base (a handful on a regular face, about its area over h₀² for h₀
    /// the size at which that holds for every cell off a fold), that question and at most five normals per cell; along
    /// a fold about two cells per halving down to the minimum size, up to the first fold. One layout of the face for
    /// its range. At most (diagonal of the face in space / minimum size)² cells for a normal cone that never narrows.
    fn fold_check(&self, body: Option<BodyId>) -> Vec<DeepCheckError>;

    /// The part of [`AnalysisWorld::fold_check`] for `faces` alone: those of them whose surface folds over itself inside
    /// them. The check of an operation that puts faces onto more of their surfaces than their creator proved regular.
    ///
    /// # Preconditions
    /// The faces live in this world, and their loops are valid ([`AnalysisWorld::check_faces`]).
    ///
    /// # Cost
    /// That of [`AnalysisWorld::fold_check`] for the faces.
    fn fold_check_faces(&self, faces: &[FaceId]) -> Vec<DeepCheckError>;

    /// The mesh of every face of `faces` at `quality`, in their order: each the mesh [`AnalysisFaceRef::mesh`] gives
    /// for it, as [`Tessellation`] meshes it among all faces of the world. The faces of the bodies of `faces` are
    /// tessellated together (no edge joins two bodies), once for all of them, e.g. to inspect the meshes of a body
    /// without meshing the faces of the other bodies.
    ///
    /// # Preconditions
    /// The faces exist; as for [`Tessellation::new`], the loops of the faces of their bodies are closed.
    ///
    /// # Cost
    /// The tessellation of every face of the bodies of `faces`, spread over the threads, once for all of them (where
    /// [`AnalysisFaceRef::mesh`] tessellates the body of each face asked).
    fn meshes(&self, faces: &[FaceId], quality: MeshQuality) -> Vec<FaceMesh>;

    /// The triangulation of the boundary of every face of `faces` alone, in their order: what each covers of its
    /// surface, without a point inside it. For whoever needs the region and not the shape of the surface in it, at a
    /// cost that depends on the faces asked alone.
    ///
    /// # Parameters
    /// - `faces`: the faces, each with the chord it samples its boundary from (at most the chord of `quality`; a finer
    ///   one where its boundary crossed where it was used, [`finer_boundary_chord`]); they share the samples of the
    ///   edges between them, each edge at the finest chord of its faces, and no other face at such an edge is asked
    ///   for its own.
    /// - `quality`: how far the polylines of the edges may turn from point to point, and the chord of the faces that
    ///   ask for no finer one.
    ///
    /// # Returns
    /// One triangulation per face of `faces`.
    ///
    /// # Preconditions
    /// The faces exist, each once; as for [`Tessellation::new`], their loops are closed.
    ///
    /// # Cost
    /// One or two triangulations of the boundary per face of `faces`, spread over the threads; none of any other face
    /// of their bodies.
    fn boundary_meshes(&self, faces: &[(FaceId, f64)], quality: MeshQuality) -> Vec<BoundaryMesh>;

    /// The volume, the centroid and the inertia tensor about the centroid (density 1) of the region the faces `faces`
    /// enclose, by the divergence theorem over them as [`AnalysisBodyRef::mass_properties`] takes it over the faces of
    /// a solid, which is this for all faces of the solid: e.g. the region two solids share, bounded by pieces of the
    /// faces of both, which belong to two bodies. `target` bounds the error of the volume, in mm³; the integrals of
    /// the centroid and the inertia are bounded alike in units of the box of the faces.
    ///
    /// # Parameters
    /// - `faces`: the faces that bound the region, of any bodies of this world, each once.
    /// - `target`: the largest error of the volume, in mm³.
    ///
    /// # Returns
    /// The mass properties of the region for density 1.
    ///
    /// # Preconditions
    /// `faces` is not empty; the faces are valid (their loops closed) and together bound a region with their normals
    /// (out of the material of their bodies) out of it: every edge of a face of the set lies between two faces of the
    /// set, or the faces of the set meet along it within the tolerances, as the pieces two solids share after
    /// imprinting do. A violation is not checked; it gives a volume that is not positive, which is a bug
    /// ([`pm_errors::BugKind::Inconsistent`]), or a wrong one. `target` > 0 and finite.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] as for [`AnalysisBodyRef::mass_properties`].
    ///
    /// # Cost
    /// As [`AnalysisBodyRef::mass_properties`] for these faces, and their edges found once.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// # use pm_geometry::{Curve, Frame, Line, Line2, PCurve, Plane, Surface};
    /// # use pm_naming::{Name, Token};
    /// # use pm_numerics::{Vec2, Vec3};
    /// # use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, VertexId, World};
    /// use pm_topology::FaceId;
    ///
    /// // A cube of edge 2 from the origin, built face by face. Its six faces enclose a volume of 8 about (1, 1, 1).
    /// # let mut world = World::new();
    /// # let body = world.add_body(BodyKind::Solid, Name::numbered(None, Token::Body, 1));
    /// # let shell = world.add_shell(body);
    /// # let p = |i: usize| Vec3::new((i & 1) as f64 * 2.0, (i >> 1 & 1) as f64 * 2.0, (i >> 2 & 1) as f64 * 2.0);
    /// # let vertices: Vec<VertexId> = (0..8).map(|i| world.add_vertex(p(i), None, None)).collect();
    /// # let mut edges = std::collections::BTreeMap::new();
    /// # // Each face by its corners counterclockwise seen from outside, with its outward normal.
    /// # let quads: [([usize; 4], Vec3); 6] = [
    /// #     ([0, 2, 3, 1], -Vec3::Z), ([4, 5, 7, 6], Vec3::Z), ([0, 1, 5, 4], -Vec3::Y),
    /// #     ([2, 6, 7, 3], Vec3::Y), ([0, 4, 6, 2], -Vec3::X), ([1, 3, 7, 5], Vec3::X),
    /// # ];
    /// # let mut faces: Vec<FaceId> = Vec::new();
    /// # for (n, (corners, normal)) in quads.iter().enumerate() {
    /// #     let (a, b) = (p(corners[0]), p(corners[1]));
    /// #     let frame = Frame::new(a, *normal, b - a).expect("not parallel");
    /// #     let plane = Plane::new(frame);
    /// #     let uv = |x: Vec3| Vec2::new((x - a).dot(frame.x()), (x - a).dot(frame.y()));
    /// #     let lanes = (0..4).map(|k| {
    /// #         let (i, j) = (corners[k], corners[(k + 1) % 4]);
    /// #         let (lo, hi) = (i.min(j), i.max(j));
    /// #         let edge = *edges.entry((lo, hi)).or_insert_with(|| {
    /// #             let line = Curve::Line(Line::new(p(lo), (p(hi) - p(lo)) * 0.5));
    /// #             world.add_edge(line, 0.0, 2.0, Some(vertices[lo]), Some(vertices[hi]), None, None)
    /// #         });
    /// #         let (from, to) = (uv(p(i)), uv(p(j)));
    /// #         let direction = if i == lo { Direction::Along } else { Direction::Against };
    /// #         let start = if i == lo { from } else { to };
    /// #         let end = if i == lo { to } else { from };
    /// #         LaneSpec { edge, direction, pcurve: PCurve::Line2(Line2::new(start, (end - start) * 0.5)) }
    /// #     }).collect();
    /// #     let name = Name::numbered(None, Token::Side, n as u32 + 1);
    /// #     let loops = vec![LoopSpec { lanes }];
    /// #     faces.push(world.add_face(shell, Surface::Plane(plane), Facing::Outward, name, None, loops));
    /// # }
    /// let region = world.enclosed_mass_properties(&faces, 1e-9).expect("converges");
    /// assert!((region.volume - 8.0).abs() < 1e-9);
    /// assert!(region.centroid.dist(Vec3::new(1.0, 1.0, 1.0)) < 1e-9);
    /// ```
    fn enclosed_mass_properties(&self, faces: &[FaceId], target: f64) -> Result<MassProperties, SolveError>;

    /// The minimum distance between the elements `a` and `b` (a face trimmed by its loops, an edge over its range or a
    /// vertex, in any pairing) and the two nearest points, by branch and bound over pieces of both with lower bounds
    /// from enclosures of second order and upper bounds from Newton on the squared distance; see the module
    /// `distance`. The distance is that of the feet, a local minimum to the rounding of Newton; the search proves that
    /// no pair of points lies closer by more than [`pm_numerics::MEASURE_ACCURACY`] times the diagonal of the box of
    /// both, unless the nearest points form a curve or an area and the search ends at [`DISTANCE_MAX_PAIRS`] with the
    /// bound it proved ([`Distance::lower`]).
    ///
    /// # Parameters
    /// - `a`: the first element; the first foot lies on it.
    /// - `b`: the second element; the second foot lies on it.
    ///
    /// # Returns
    /// The distance, the feet and the proven lower bound.
    ///
    /// # Preconditions
    /// Both elements exist in the world; the faces are bounded (their ranges in the parameter plane are finite).
    ///
    /// # Cost
    /// Per pair of pieces taken from the queue: the enclosures of two halves (a bound of the derivatives, a cone and a
    /// box each), a Newton solve of up to four unknowns with second derivatives, and for a piece of a face not yet
    /// classified a projection onto each nearby edge of the face and one classification. An isolated minimum takes
    /// some ten pairs per halving of its pieces; at most [`DISTANCE_MAX_PAIRS`] pairs. One allocation per pair in the
    /// queue.
    fn distance(&self, a: Element, b: Element) -> Distance;

    /// The point of `faces` nearest to `point` and the normal of the Face there, from the certified distance
    /// ([`AnalysisWorld::distance`]) of a probe vertex at `point` to each Face.
    ///
    /// # Parameters
    /// - `point`: where to measure from, in model space.
    /// - `faces`: the Faces, of this world.
    ///
    /// # Returns
    /// The nearest point, the unit normal of its Face there (out of the material) and the distance. Empty where there is
    /// no single nearest point: `faces` is empty, the search of a Face ended at its limit with a distance that is not
    /// certified (the nearest points form a curve or an area, as for a point on the axis of a cylinder), or two Faces
    /// are equally near with feet at different places.
    ///
    /// # Preconditions
    /// Every Face exists in this world and is bounded.
    ///
    /// # Cost
    /// One certified distance per Face ([`AnalysisWorld::distance`]), one projection onto the Face found; the clone of
    /// the world is O(1).
    fn nearest_on_faces(&self, point: Vec3, faces: &[FaceId]) -> Option<NearestPoint>;

    /// Whether the elements `a` and `b` come within `tol` of each other: the search of [`AnalysisWorld::distance`],
    /// ended at the first two points within `tol` or once no two points can come within it. Where it ends at its
    /// target instead, the minimum it found decides.
    ///
    /// # Preconditions
    /// As for [`AnalysisWorld::distance`]; `tol` is not negative.
    ///
    /// # Cost
    /// At most that of [`AnalysisWorld::distance`]; elements that touch along a curve or an area, where the minimum
    /// takes longest, end at the first pair of pieces whose points lie within `tol`.
    fn come_within(&self, a: Element, b: Element, tol: f64) -> bool;

    /// Whether the solids `a` and `b` touch: they share volume, or two of their faces come within the sum of their
    /// tolerances ([`AnalysisWorld::come_within`], the tolerance of a face the largest of its edges, at least the
    /// linear resolution), so that they meet in a face, an edge or a point. Where no faces come that close, one shares
    /// volume with the other only if it lies in it: a point of a face of each is classified in the other.
    ///
    /// # Preconditions
    /// Both are solids of this world with closed shells.
    ///
    /// # Cost
    /// A box tree of the faces of `b`, a query per face of `a`, and [`AnalysisWorld::come_within`] for each pair of
    /// faces whose boxes, grown by their tolerances, meet; for solids whose faces lie apart, a classification of a
    /// point in each.
    fn bodies_touch(&self, a: BodyId, b: BodyId) -> bool;

    /// The shape of `element`: the kind of its geometry and its measures (a plane with its normal out of the
    /// material, a cylinder with its radius and axis, a circle with its centre, a line with its direction, a vertex
    /// with its point), [`Shape::Free`] for a free form.
    ///
    /// # Preconditions
    /// The element exists in the world.
    ///
    /// # Cost
    /// O(1); for a face on a surface of revolution the range of the face ([`OrientedFaceRef::uv_box`]).
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::prelude::*;
    /// use pm_analysis::{Element, Shape};
    /// use pm_numerics::Vec3;
    /// use pm_topology::World;
    ///
    /// let mut world = World::new();
    /// let v = world.add_vertex(Vec3::new(1.0, 2.0, 3.0), None, None);
    /// assert_eq!(world.shape(Element::Vertex(v)), Shape::Point(Vec3::new(1.0, 2.0, 3.0)));
    /// ```
    fn shape(&self, element: Element) -> Shape;

    /// How far `element` may lie from its exact place: the largest tolerance of the edges of a face, of an edge and
    /// its vertices, of a vertex; at least the linear resolution. Two elements agree within the sum of their
    /// tolerances.
    ///
    /// # Preconditions
    /// The element exists in the world.
    ///
    /// # Cost
    /// O(edges of a face); O(1) for an edge or a vertex.
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::Element;
    /// use pm_analysis::prelude::*;
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    /// use pm_topology::World;
    ///
    /// let mut world = World::new();
    /// let v = world.add_vertex(Vec3::ZERO, None, None);
    /// assert_eq!(world.tolerance(Element::Vertex(v)), LINEAR_RESOLUTION);
    /// ```
    fn tolerance(&self, element: Element) -> f64;

    /// What `a` and `b` measure against each other: their distance ([`AnalysisWorld::distance`]), the angle between
    /// planes and lines, the distance of parallel planes and of centres or axes ([`PairMeasure`]). Parallel means
    /// parallel within the sum of the tolerances of both over the diagonal of their box.
    ///
    /// # Preconditions
    /// As for [`AnalysisWorld::distance`].
    ///
    /// # Cost
    /// That of [`AnalysisWorld::distance`] and of two shapes.
    fn measure_pair(&self, a: Element, b: Element) -> PairMeasure;

    /// The continuity of the faces across each of `edges`, sampled at `segments` + 1 parameters evenly spaced over
    /// the range of the edge and judged up to `required` against `tolerances`: per sample the gap (G0), the angle of
    /// the normals (G1), the curvatures across the edge (G2) and their rates (G3, from third derivatives); per edge
    /// its kind (an open edge and a corner are not judged), its worst judgement, the largest value of each level where
    /// the lower ones hold and its worst place, both refined between their neighbouring samples by Brent's method. See
    /// the module `continuity`.
    ///
    /// # Parameters
    /// - `edges`: the edges, in the order of the result.
    /// - `required`: the highest level judged.
    /// - `tolerances`: the tolerance of each level.
    /// - `segments`: the number of segments each edge is sampled in.
    ///
    /// # Returns
    /// The continuity of each edge, in the order of `edges`.
    ///
    /// # Preconditions
    /// The edges exist; every tolerance is positive and finite; `segments` ≥ 1.
    ///
    /// # Errors
    /// Per edge [`SolveError::NotConverged`] if the quadrature of the length of a segment does not converge.
    ///
    /// # Cost
    /// Per edge `segments` + 1 samples of two evaluations of third derivatives each, and the length of every segment;
    /// per level a refinement of up to [`pm_numerics::EXTREMUM_MAX_STEPS`] samples. The edges in parallel.
    fn continuity(
        &self,
        edges: &[EdgeId],
        required: Continuity,
        tolerances: &ContinuityTolerances,
        segments: usize,
    ) -> Vec<Result<EdgeContinuity, SolveError>>;

    /// The open edges of `bodies` that lie along an open edge of another face, each with the nearest such edge: two
    /// sheets that meet without sharing an edge. An edge lies along another where nine probes of it, the ends among
    /// them, are within [`CONTINUITY_BESIDE_SHARE`] of its length from the other, which may be longer: then only the
    /// shorter one lies along the longer. In the order of the bodies and of their edges.
    ///
    /// # Preconditions
    /// The bodies exist.
    ///
    /// # Cost
    /// O(n log n) for n open edges to find those whose boxes come near, then nine projections onto the curve of each;
    /// the edges in parallel. An edge of two faces costs nothing.
    fn open_joints(&self, bodies: &[BodyId]) -> Vec<OpenJoint>;

    /// The continuity between the faces of the two edges of each of `joints`, as [`AnalysisWorld::continuity`] gives it
    /// for the faces of one edge, each sample of the edge against the nearest point of the one it lies along: G0 is the
    /// distance between the sheets. The faces may face either way.
    ///
    /// # Parameters
    /// As for [`AnalysisWorld::continuity`], with the joints in the place of the edges.
    ///
    /// # Preconditions
    /// As for [`AnalysisWorld::continuity`]; both edges of a joint bound exactly one face
    /// ([`AnalysisWorld::open_joints`] gives such).
    ///
    /// # Errors
    /// As [`AnalysisWorld::continuity`].
    ///
    /// # Cost
    /// That of [`AnalysisWorld::continuity`], and a projection onto a curve per sample.
    fn continuity_beside(
        &self,
        joints: &[OpenJoint],
        required: Continuity,
        tolerances: &ContinuityTolerances,
        segments: usize,
    ) -> Vec<Result<EdgeContinuity, SolveError>>;
}

impl AnalysisFaceRef for FaceRef<'_> {
    fn bounding_box(self, frame: &Transform) -> Box3 {
        self.space_box().transformed(frame)
    }

    fn loop_crossings(self) -> Vec<DeepCheckError> {
        check::loop_crossings(self)
    }

    fn mesh(self, quality: MeshQuality) -> FaceMesh {
        let [mesh] = mesh::meshes_of(self.world(), &[self.id()], quality)
            .try_into()
            .expect("one mesh per face asked");
        mesh
    }

    fn side_normals(self, uvs: &[Vec2], triangles: &[u32]) -> Vec<Vec3> {
        let mut normals = Vec::with_capacity(triangles.len());
        for t in triangles.as_chunks::<3>().0 {
            for i in 0..3 {
                let (a, b) = (t[i] as usize, t[(i + 1) % 3] as usize);
                normals.push(self.normal((uvs[a] + uvs[b]) * 0.5));
            }
        }
        normals
    }

    fn area(self) -> Result<f64, SolveError> {
        mass::single_face_area(self)
    }

    fn area_centroid(self) -> Result<(f64, Vec3), SolveError> {
        mass::single_face_centroid(self)
    }

    fn curvature_at(self, uv: Vec2) -> Option<PointCurvature> {
        surface_curvature::curvature_at(self, uv)
    }

    fn mesh_curvatures(self, mesh: &FaceMesh) -> Vec<[f64; 2]> {
        surface_curvature::mesh_curvatures(self, mesh)
    }

    fn curvature_near(self, p: Vec3) -> Option<(Vec3, PointCurvature)> {
        let (uv, _) = self.surface().project(p, self.uv_box());
        let curvature = surface_curvature::curvature_at(self, uv)?;
        Some((self.point(uv), curvature))
    }

    fn isoline_combs(
        self,
        axes: &[ParameterAxis],
        lines: usize,
        density: usize,
    ) -> Result<Vec<Vec<CombTooth>>, IntersectionError> {
        surface_curvature::isoline_combs(self, axes, lines, density)
    }
}

impl AnalysisEdgeRef for EdgeRef<'_> {
    fn bounding_box(self, frame: &Transform) -> Box3 {
        self.space_box().transformed(frame)
    }

    fn polyline(self, chord: f64) -> Vec<Vec3> {
        self.curve().polyline(self.t0(), self.t1(), chord, None)
    }

    fn samples(self, quality: MeshQuality) -> Vec<f64> {
        if self.lanes().next().is_none() {
            return tessellate::edge_samples(self, quality.chord(), quality.angle(), tessellate::SpanSamples::Every);
        }
        mesh::samples_of(self.world(), self.id(), quality)
    }

    fn deviation(self) -> f64 {
        check::edge_deviation(self)
    }

    fn below_minimum_size(self) -> Option<f64> {
        check::below_minimum_size(self)
    }

    fn largest_tolerance_borne(self) -> f64 {
        check::largest_tolerance_borne(self)
    }

    fn missed_continuity(self, required: Continuity, segments: usize) -> Vec<MissedOrder> {
        continuity::missed_continuity(self, required, segments)
    }

    fn joint_mismatch(self, segments: usize) -> Option<JointMismatch> {
        continuity::joint_mismatch(self, segments)
    }

    fn sharpest_place(self, segments: usize) -> Option<(f64, f64)> {
        continuity::sharpest_place(self, segments)
    }

    fn joins_near_smoothly(self) -> bool {
        continuity::joins_near_smoothly(self)
    }

    fn comb(self, density: usize) -> Vec<Vec<CombTooth>> {
        self.curve().comb(self.t0(), self.t1(), density)
    }
}

impl AnalysisVertexRef for VertexRef<'_> {
    fn bounding_box(self, frame: &Transform) -> Box3 {
        Box3::from_point(frame.apply_point(self.point()))
    }

    fn deviation(self) -> f64 {
        check::vertex_deviation(self)
    }
}

impl AnalysisBodyRef for BodyRef<'_> {
    fn bounding_box(self, frame: &Transform) -> Box3 {
        self.faces().fold(Box3::empty(), |b, f| b.union(&f.bounding_box(frame)))
    }

    fn mass_properties(self, target: f64) -> Result<MassProperties, SolveError> {
        mass::mass_properties(self, target)
    }

    fn area(self, target: f64) -> Result<f64, SolveError> {
        mass::area(self, target)
    }

    fn face_areas(self, target: f64) -> Result<Vec<(FaceId, f64)>, SolveError> {
        mass::face_areas(self, target)
    }

    fn area_and_mass_properties(self, area_target: f64, mass_target: f64) -> Result<(f64, MassProperties), SolveError> {
        mass::area_and_mass_properties(self, area_target, mass_target)
    }

    fn measure(self) -> Result<BodyMeasure, MeasureError> {
        mass::measure(self)
    }

    fn area_sensitivity(self, target: QuadratureTarget) -> Result<f64, SolveError> {
        curvature::area_sensitivity(self, target)
    }
}

impl AnalysisWorld for World {
    fn deep_check(&self, body: Option<BodyId>) -> Vec<DeepCheckError> {
        check::deep_check(self, body)
    }

    fn deep_check_since(&self, previous: &World, body: Option<BodyId>) -> Vec<DeepCheckError> {
        check::deep_check_since(self, previous, body)
    }

    fn check_faces(&self, faces: &[FaceId]) -> Vec<DeepCheckError> {
        check::check_faces(self, faces)
    }

    fn fold_check(&self, body: Option<BodyId>) -> Vec<DeepCheckError> {
        check::fold_check(self, body)
    }

    fn fold_check_faces(&self, faces: &[FaceId]) -> Vec<DeepCheckError> {
        check::fold_check_faces(self, faces)
    }

    fn distance(&self, a: Element, b: Element) -> Distance {
        distance::distance(self, a, b)
    }

    fn nearest_on_faces(&self, point: Vec3, faces: &[FaceId]) -> Option<NearestPoint> {
        nearest::nearest_on_faces(self, point, faces)
    }

    fn meshes(&self, faces: &[FaceId], quality: MeshQuality) -> Vec<FaceMesh> {
        mesh::meshes_of(self, faces, quality)
    }

    fn boundary_meshes(&self, faces: &[(FaceId, f64)], quality: MeshQuality) -> Vec<BoundaryMesh> {
        mesh::boundary_meshes_of(self, faces, quality)
    }

    fn enclosed_mass_properties(&self, faces: &[FaceId], target: f64) -> Result<MassProperties, SolveError> {
        mass::enclosed_mass_properties(self, faces, target)
    }

    fn come_within(&self, a: Element, b: Element, tol: f64) -> bool {
        distance::come_within(self, a, b, tol)
    }

    fn bodies_touch(&self, a: BodyId, b: BodyId) -> bool {
        distance::bodies_touch(self, a, b)
    }

    fn shape(&self, element: Element) -> Shape {
        inquiry::shape(self, element)
    }

    fn tolerance(&self, element: Element) -> f64 {
        inquiry::tolerance(self, element)
    }

    fn measure_pair(&self, a: Element, b: Element) -> PairMeasure {
        inquiry::measure_pair(self, a, b)
    }

    fn continuity(
        &self,
        edges: &[EdgeId],
        required: Continuity,
        tolerances: &ContinuityTolerances,
        segments: usize,
    ) -> Vec<Result<EdgeContinuity, SolveError>> {
        continuity::continuity(self, edges, required, tolerances, segments)
    }

    fn open_joints(&self, bodies: &[BodyId]) -> Vec<OpenJoint> {
        continuity::open_joints(self, bodies)
    }

    fn continuity_beside(
        &self,
        joints: &[OpenJoint],
        required: Continuity,
        tolerances: &ContinuityTolerances,
        segments: usize,
    ) -> Vec<Result<EdgeContinuity, SolveError>> {
        continuity::continuity_beside(self, joints, required, tolerances, segments)
    }
}

/// The extensions of this layer, to import with `use pm_analysis::prelude::*`.
pub mod prelude {
    pub use crate::{
        AnalysisBodyRef, AnalysisEdgeRef, AnalysisFaceRef, AnalysisLaneRef, AnalysisModelFace, AnalysisVertexRef,
        AnalysisWorld,
    };
}

#[cfg(test)]
mod body_mesh_tests;
#[cfg(test)]
mod continuity_tests;
#[cfg(test)]
mod distance_tests;
#[cfg(test)]
mod surface_curvature_tests;
#[cfg(test)]
mod tests;
