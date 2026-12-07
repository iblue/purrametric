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
//! # Preconditions
//!
//! A violated precondition is a bug of the caller and aborts with `assert!` and a message; a violated invariant of a
//! cage after an operation is raised with [`pm_errors::Bug::raise`].
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]
