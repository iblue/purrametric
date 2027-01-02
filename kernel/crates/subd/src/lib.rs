//! Subdivision surfaces: a control cage (a polygonal mesh with creases), the operations that edit it, and its surface
//! as a complex of polynomial patches on NURBS surfaces.
//!
//! | Part | What |
//! |---|---|
//! | the cage | vertices, edges and faces with their tags, stored in persistent arenas; the dense index of its adjacency |
//! | operations | one function per tool, each from a cage and its parameters to a valid cage or an error |
//! | refinement | the rules of Catmull and Clark with sharp and semi-sharp creases, generic over the type of a point |
//! | the surface | cells and their levels, caps around irregular vertices, rectangles of cells, the complex of patches |
//!
//! The surface of a cage is defined once: where the cage is regular it is the bicubic B-spline of the limit surface,
//! around an irregular vertex a cap of degree 5 that is G1 across its spokes. The display, the conversion into a body
//! and every query evaluate this one complex.
//!
//! This crate knows no topology of the kernel. Its result is geometry with incidences; the layer of the operations
//! builds bodies from it. Geometry of other features enters as curves, surfaces and functions.
//!
//! # The cage
//!
//! A [`Cage`] is immutable and changes only through a [`CageBuilder`], which gives every element a number that is
//! never given twice; the name of an element is made of that number ([`Cage::name_of`]). The adjacency is the dense
//! half-edge index [`CageTopology`], cached per version of the topology. The kind of a vertex ([`VertexKind`]) and its
//! sectors follow from the tags and the edges around it and are never stored. [`Cage::check`] verifies every
//! invariant and names the element that violates one ([`CageError`]).
//!
//! # Operations
//!
//! [`Cage::apply`] runs a [`CageOp`] and is the only way a cage changes: it never changes its input and returns a
//! valid cage with the elements the tool created and leaves selected ([`Applied`]), or an error that names the
//! elements or the parameter at fault.
//!
//! The tools that edit the topology are [`CageOp::Face`], [`CageOp::ExtrudeFaces`], [`CageOp::ExtrudeEdges`],
//! [`CageOp::Inset`], [`CageOp::InsertLoop`], [`CageOp::OffsetEdges`], [`CageOp::InsertPoint`], [`CageOp::Subdivide`],
//! [`CageOp::Bevel`], [`CageOp::Bridge`] and [`CageOp::FillHole`]; each has a parameter type that says what it does, how
//! lengths are measured and what it leaves selected.
//!
//! The tools that need the surface of the cage are [`CageOp::Interpolate`], [`CageOp::Pull`] and [`CageOp::Thicken`]; the
//! round primitives are [`CageOp::Disc`], [`CageOp::Cylinder`], [`CageOp::Cone`], [`CageOp::Sphere`],
//! [`CageOp::Quadball`] and [`CageOp::Torus`]. They work with the limit points of the vertices: [`Layout::limit_stencil`]
//! is the point where the surface passes through a vertex as a weighted sum of the vertices of the cage, and
//! [`Layout::solve_limit_points`] places vertices so that their limit points are nearest to targets in least squares.
//! # Symmetry
//!
//! A component can be stored as its fundamental domain and its group ([`Symmetry`], [`SymmetryKind`], [`Group`]): at
//! up to three mutually perpendicular mirror planes (Mirror Symmetry) or about an axis (Radial Symmetry). The tools
//! [`CageOp::MirrorSymmetry`], [`CageOp::RadialSymmetry`] and [`CageOp::ClearSymmetry`] set it up and remove it;
//! [`Cage::expansion`] gives the whole cage with the source and the image of every element ([`Expansion`]); an operation
//! that names elements of a symmetric component runs on the expansion and its result is folded back into the domain
//! ([`Cage::apply_images`] says which image of each element the caller means). [`CageOp::Slice`] cuts a cage at a plane.
//!
//! # Exchange
//!
//! [`ObjMesh::parse`] and [`Cage::from_obj`] read the faces of an OBJ text (Import Mesh, also as [`CageOp::ImportMesh`]),
//! [`Cage::to_obj`] writes a cage (Export Mesh).
//!
//! # Curves and Surfaces of other features
//!
//! A chain of curves ([`pm_geometry::CurveChain`]) is fitted by [`fit_chain`]: samples at equal fractions of its arc
//! length between its kinks and the cage points whose boundary or crease curve (the cubic B-spline) passes through them.
//! The tools built on it are [`CageOp::ExtrudeCurves`], [`CageOp::Revolve`], [`CageOp::Sweep`], [`CageOp::Loft`],
//! [`CageOp::Pipe`] and [`CageOp::FromFaces`], which place a cage so that the limit points of its vertices lie at samples
//! of the geometry, and [`CageOp::Match`], which places a boundary chain on a target and reports the deviation of the surface
//! from it ([`Applied::deviation`]). A geometry source can be seen through the group element of each vertex
//! ([`SeenSource`]), so that under a symmetry an image is pulled to the image of its source's target.
//!
//! # Walking the cage and selecting
//!
//! [`CageTopology`] walks the cage: the edge ring ([`CageTopology::edge_ring`]), the edge loop
//! ([`CageTopology::edge_loop`]), the face loop ([`CageTopology::face_loop`]), boundary chains
//! ([`CageTopology::boundary_chain`], [`CageTopology::boundary_chains`]) and the boundary of a region of faces
//! ([`CageTopology::region_boundary`]), each with its stop conditions. [`Cage::select`] answers the queries of the
//! selection tools ([`SelectQuery`]): loops, rings, grow and shrink, the path between two elements, linked components,
//! the sets of Select Similar, all and invert.
//!
//! # Refinement
//!
//! [`Mesh::refine`] is one step of the rules of Catmull and Clark with creases, generic over the point type
//! ([`RefinePoint`]): the same code refines positions, and stencils ([`Stencil`]) that say which cage vertices a
//! refined point is a weighted sum of. A [`Recipe`] notes the sums of a computation with points once, e.g. of several
//! steps of the refinement, and computes them again for other positions without the connectivity.
//!
//! # Preconditions
//!
//! A violated precondition is a bug of the caller and aborts with `assert!` and a message; a violated invariant of a
//! cage after an operation is raised with [`pm_errors::Bug::raise`].
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod apply;
mod builder;
mod cage;
mod cap;
mod check;
mod complex;
mod content;
mod cuts;
mod delta;
mod display;
mod error;
mod fan;
mod fans;
mod findings;
mod frame;
mod grid;
mod ids;
mod joints;
mod kinds;
mod layout;
mod limit;
mod limit_solve;
mod limit_solve_facing;
mod local;
mod locator;
mod obj;
mod objective;
mod ops;
mod query;
mod recipe;
mod refine;
use pm_geometry::subd::sharpness;
mod sites;
mod source;
mod stencil;
mod store;
mod subd_error;
mod surface;
mod surface_frames;
mod symmetry;
mod topology;

// Walking the cage, the selection queries, and the measures of faces the tools that edit the topology use.
mod measure;
mod mesh_obj;
mod moved;
mod select;
mod walk;

#[cfg(test)]
mod apply_tests;
#[cfg(test)]
mod cage_tests;
#[cfg(test)]
mod cap_surface_tests;
#[cfg(test)]
mod cap_tests;
#[cfg(test)]
mod closure_tests;
#[cfg(test)]
mod content_tests;
#[cfg(test)]
mod corner_tests;
#[cfg(test)]
mod cost_tests;
#[cfg(test)]
mod cuts_tests;
#[cfg(test)]
mod delta_tests;
#[cfg(test)]
mod display_tests;
#[cfg(test)]
mod exact_tests;
#[cfg(test)]
mod fan_test_support;
#[cfg(test)]
mod fans_tests;
#[cfg(test)]
mod findings_tests;
#[cfg(test)]
mod frame_tests;
#[cfg(test)]
mod layout_tests;
#[cfg(test)]
mod limit_solve_tests;
#[cfg(test)]
mod limit_tests;
#[cfg(test)]
mod limit_weights_tests;
#[cfg(test)]
mod moved_tests;
#[cfg(test)]
mod obj_tests;
#[cfg(test)]
mod objective_survey;
#[cfg(test)]
mod objective_tests;
#[cfg(test)]
mod ops_round_tests;
#[cfg(test)]
mod ops_shape_tests;
#[cfg(test)]
mod ops_surface_tests;
#[cfg(test)]
mod ops_tag_tests;
#[cfg(test)]
mod ops_test_support;
#[cfg(test)]
mod ops_tests;
#[cfg(test)]
mod ops_thicken_tests;
#[cfg(test)]
mod ops_topology_tests;
#[cfg(test)]
mod query_tests;
#[cfg(test)]
mod rectangle_net_tests;
#[cfg(test)]
mod rules_tests;
#[cfg(test)]
mod shape_tests;
#[cfg(test)]
mod slice_tests;
#[cfg(test)]
mod surface_frames_tests;
#[cfg(test)]
mod surface_support;
#[cfg(test)]
mod surface_tests;
#[cfg(test)]
mod survey_tests;
#[cfg(test)]
mod symmetry_checks_tests;
#[cfg(test)]
mod symmetry_ops_tests;
#[cfg(test)]
mod symmetry_rules_tests;
#[cfg(test)]
mod symmetry_tests;
#[cfg(test)]
mod test_support;
#[cfg(test)]
mod topology_test_support;
#[cfg(test)]
mod update_tests;

pub use apply::{Applied, CageOp};
pub use builder::{Built, CageBuilder};
pub use cage::{Cage, CageEdge, CageFace, CageVertex, Element, ElementKind, Elements};
pub use cap::{Cap, CapTable, FrameEntry};
pub use complex::{CapVertex, CellKey, Complex, ComplexEdge, ComplexFace, Component, FaceKind, SideEdge, SubdFaces};
pub use content::{CageContent, ContentError, EdgeContent, FaceContent, VertexContent};
pub use delta::CageChanges;
pub use display::{FaceMesh, SUBD_DENSITY_MAX, SUBD_TRIANGLES_MAX, SurfaceMesh};
pub use error::{CageError, Invariant, Parameter};
pub use fan::{CORNER_CAP_CELLS, FanShape};
pub use findings::{CornerFrame, FindingCounts, Findings, IrregularVertex};
pub use frame::{
    CAP_DEGREE, CAP_ORDER, CapNet, CellPoints, FRAME_DEGREE, FRAME_ORDER, FanPoints, FrameNet, Frames, SpokePoints,
};
pub use ids::{CageEdgeId, CageFaceId, CageVertexId, EdgeIndex, FaceIndex, HalfEdgeIndex, VertexIndex};
pub use kinds::VertexKind;
pub use layout::Layout;
pub use limit::LimitWeights;
pub use limit_solve::LimitSolution;
pub use ops::cuboid::BoxParameters;
pub use ops::plane::PlaneParameters;
pub use ops::{Anchor, FACES_PER_DIRECTION_MAX, Placement};
pub use query::{Evaluation, Location};
pub use recipe::{Recipe, Recorded};
pub use refine::{FaceParent, Mesh, PointOrigin, Refined, Restricted};
pub use sharpness::{EdgePointRule, FACE_SIDES_MAX, SHARPNESS_MAX, Sharpness, VALENCE_MAX};
pub use source::{GeometrySource, NoGeometry, SeenSource};
pub use stencil::{RefinePoint, Stencil};
pub use subd_error::SubdError;
pub use topology::{CageTopology, Fan, Sector};

// The operations on the topology, the tags and the shape.
pub use ops::circularize::CircularizeParameters;
pub use ops::collapse::CollapseParameters;
pub use ops::crease::CreaseParameters;
pub use ops::delete::DeleteParameters;
pub use ops::detach::DetachParameters;
pub use ops::dissolve::DissolveParameters;
pub use ops::duplicate::DuplicateParameters;
pub use ops::flatten::FlattenParameters;
pub use ops::flip::FlipParameters;
pub use ops::freeze::FreezeParameters;
pub use ops::mirror::MirrorParameters;
pub use ops::set_position::{Coordinate, SetPositionParameters};
pub use ops::sharpness::SharpnessParameters;
pub use ops::slide::{SlideParameters, SlideTarget};
pub use ops::smooth::{SMOOTH_STEPS_MAX, SmoothParameters};
pub use ops::soft::{Falloff, Reach, SoftSelection};
pub use ops::spin::SpinEdgeParameters;
pub use ops::stitch::{StitchParameters, StitchPosition};
pub use ops::straighten::StraightenParameters;
pub use ops::transform::{TransformParameters, TransformSpace};
pub use ops::unweld::UnweldParameters;
pub use ops::weld::{WeldByDistanceParameters, WeldParameters, WeldTarget};
pub use pm_geometry::{Motion, MotionMap};
// The tools that edit the topology, the selection queries and the walks.
pub use ops::bevel::BevelParameters;
pub use ops::bridge::{BridgeParameters, BridgeSide};
pub use ops::extrude::{EdgeDirection, ExtrudeDirection, ExtrudeEdgesParameters, ExtrudeFacesParameters};
pub use ops::face::{FaceParameters, FacePoint};
pub use ops::fill_hole::{FillHoleParameters, HoleFill};
pub use ops::insert_loop::{InsertLoopParameters, LoopSpacing};
pub use ops::insert_point::{CagePoint, InsertPointParameters};
pub use ops::inset::{InsetAmount, InsetParameters};
pub use ops::offset_edges::{OffsetEdgesParameters, OffsetSide};
pub use ops::region::Grouping;
pub use ops::subdivide::{SubdivideKind, SubdivideParameters};
pub use select::{ElementKinds, SelectQuery, SimilarKind};
pub use walk::{Chain, EdgeRing};
// The tools that need the surface of the cage.
pub use ops::interpolate::InterpolateParameters;
pub use ops::pull::{PullMode, PullParameters};
pub use ops::thicken::ThickenParameters;
// The round primitives.
pub use ops::cone::ConeParameters;
pub use ops::cylinder::CylinderParameters;
pub use ops::disc::DiscParameters;
pub use ops::quadball::QuadballParameters;
pub use ops::round::{Caps, FACES_AROUND_MIN, POLE_FACES_MAX, TIP_FACES_MAX};
pub use ops::sphere::SphereParameters;
pub use ops::torus::TorusParameters;

// Slice, the symmetry of a component and the exchange of cages as OBJ.
pub use obj::{ObjError, ObjMesh, ObjOptions};
pub use ops::slice::{SliceKeep, SliceParameters};
pub use symmetry::{
    ClearSymmetryParameters, Expansion, Group, MIRROR_PLANES_MAX, MirrorSymmetryParameters, PLANE_ROUNDING_UNITS,
    RADIAL_COUNT_MAX, RADIAL_COUNT_MIN, RadialSymmetryParameters, Site, Symmetry, SymmetryClass, SymmetryKind,
};

// The tools that take Curves and Surfaces of other features: the chain fitted to a Curve, and the tools built on it.
#[cfg(test)]
mod curve_test_support;
mod fit;
#[cfg(test)]
mod fit_tests;
#[cfg(test)]
mod symmetry_curves_tests;

pub use fit::{
    FittedChain, Fitter, Sample, Strand, apportion, fit_chain, fit_chain_as, fit_run, is_cyclic, nearest_place,
    restarted_at, run_count,
};
pub use ops::extrude_curves::ExtrudeCurvesParameters;
pub use ops::from_faces::{FROM_FACES_SIDES, FaceSource, FromFacesParameters};
pub use ops::loft::LoftParameters;
pub use ops::match_chain::{MatchContinuity, MatchParameters};
pub use ops::pipe::{PipeEnd, PipeParameters};
pub use ops::revolve::RevolveParameters;
pub use ops::sweep::{SweepParameters, SweepRail};
