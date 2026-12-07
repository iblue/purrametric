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
//! # Refinement
//!
//! [`Mesh::refine`] is one step of the rules of Catmull and Clark with creases, generic over the point type
//! ([`RefinePoint`]): the same code refines positions, and stencils ([`Stencil`]) that say which cage vertices a
//! refined point is a weighted sum of.
//!
//! # Preconditions
//!
//! A violated precondition is a bug of the caller and aborts with `assert!` and a message; a violated invariant of a
//! cage after an operation is raised with [`pm_errors::Bug::raise`].
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod apply;
mod builder;
mod cage;
mod check;
mod error;
mod ids;
mod kinds;
mod measure;
mod ops;
mod refine;
mod select;
mod sharpness;
mod source;
mod stencil;
mod topology;
mod walk;

#[cfg(test)]
mod apply_tests;
#[cfg(test)]
mod cage_tests;
#[cfg(test)]
mod ops_tests;
#[cfg(test)]
mod test_support;
#[cfg(test)]
mod topology_test_support;

pub use apply::{Applied, CageOp};
pub use builder::{Built, CageBuilder};
pub use cage::{Cage, CageEdge, CageFace, CageVertex, Element, ElementKind, Elements};
pub use error::{CageError, Invariant, Parameter};
pub use ids::{CageEdgeId, CageFaceId, CageVertexId, EdgeIndex, FaceIndex, HalfEdgeIndex, VertexIndex};
pub use kinds::VertexKind;
pub use ops::bevel::BevelParameters;
pub use ops::bridge::{BridgeParameters, BridgeSide};
pub use ops::cuboid::BoxParameters;
pub use ops::extrude::{EdgeDirection, ExtrudeDirection, ExtrudeEdgesParameters, ExtrudeFacesParameters};
pub use ops::face::{FaceParameters, FacePoint};
pub use ops::fill_hole::{FillHoleParameters, HoleFill};
pub use ops::insert_loop::{InsertLoopParameters, LoopSpacing};
pub use ops::insert_point::{CagePoint, InsertPointParameters};
pub use ops::inset::{InsetAmount, InsetParameters};
pub use ops::offset_edges::{OffsetEdgesParameters, OffsetSide};
pub use ops::plane::PlaneParameters;
pub use ops::region::Grouping;
pub use ops::subdivide::{SubdivideKind, SubdivideParameters};
pub use ops::{Anchor, FACES_PER_DIRECTION_MAX, Placement};
pub use refine::{FaceParent, Mesh, PointOrigin, Refined};
pub use select::{ElementKinds, SelectQuery, SimilarKind};
pub use sharpness::{EdgePointRule, FACE_SIDES_MAX, SHARPNESS_MAX, Sharpness, VALENCE_MAX};
pub use source::{GeometrySource, NoGeometry};
pub use stencil::{RefinePoint, Stencil};
pub use topology::{CageTopology, Fan, Sector};
pub use walk::{Chain, EdgeRing};
