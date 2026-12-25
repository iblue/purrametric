//! Assemblies: documents of definitions (parts and assemblies) placed as components by rigid motions.
//!
//! An assembly is a set of occurrences of definitions, each placed by a pose. Nothing in an assembly changes a
//! definition, and nothing in a definition depends on an assembly: a definition is regenerated once, however often and
//! at whatever level of nesting it is placed, and its geometry is shared by all its occurrences, never copied.
//!
//! - [`AssemblyDocument`]: the table of definitions with its root assembly, the edits of the root assembly, the
//!   regeneration of the part definitions and of their mirror images, and what is derived from it: the occurrences
//!   with their poses ([`AssemblyDocument::occurrences`]), references through occurrences
//!   ([`AssemblyDocument::resolve`]), the shown poses of an exploded view ([`AssemblyDocument::shown`]), the bill of
//!   materials ([`AssemblyDocument::bom`]), the mass properties of all occurrences, and which solids of occurrences
//!   share volume ([`AssemblyDocument::interference`]).
//! - [`Definition`] and [`Content`]: a part, an assembly, or the mirror image of another definition.
//! - [`Assembly`] and [`Component`]: the components of an assembly with their stored poses, its component patterns
//!   and mirrors, its exploded views and the links of values its parts took in context.
//! - [`Pose`]: a rigid motion without a reflection.
//!
//! A component's pose has one source: stored (placed or fixed), or derived from stored poses (an instance of a
//! component pattern, a mirrored component). The seeds of a pattern or a mirror and the first component on the path of
//! its direction, axis or plane are components of the assembly the pattern or mirror belongs to, so that a derived
//! pose depends on stored poses only.
//!
//! Every component edit acts on the root assembly: a sub-assembly is a definition that other places share, and is
//! edited as a document of its own.
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod assembly;
mod bom;
mod build;
mod definition;
mod derive;
mod document;
mod element;
mod error;
mod explode;
mod foot;
mod in_context;
mod interference;
mod mate;
mod motion;
mod occurrence;
mod place;
mod pose;
mod rows;
mod solve;
mod surroundings;

#[cfg(test)]
mod advanced_tests;
#[cfg(test)]
mod cost_tests;
#[cfg(test)]
mod element_tests;
#[cfg(test)]
mod foot_tests;
#[cfg(test)]
mod in_context_tests;
#[cfg(test)]
mod mechanical_tests;
#[cfg(test)]
mod place_tests;
#[cfg(test)]
mod rows_tests;
#[cfg(test)]
mod solve_tests;
#[cfg(test)]
mod tests;

pub use assembly::{
    Assembly, AssemblyObjects, Component, ComponentMirror, ComponentPattern, ExplodeMotion, ExplodeStep, ExplodedView,
    InContextLink, MirrorPlane, Moved,
};
pub use bom::{BomRow, BomStructure};
pub use build::{BuildFailure, Built, mirrored_copy};
pub use definition::{Content, Definition, DefinitionId, Source};
pub use document::{AssemblyDocument, ComponentSettings, Incoming};
pub use element::{ElementForm, ElementKind, MateElement};
pub use error::{AssemblyError, Malformed, MateError};
pub use explode::{Exploded, Shown};
pub use interference::{AssemblyInterference, InterferenceOptions, OccurrencePair, OccurrenceSolid};
pub use mate::{
    Alignment, Along, BaseGeometry, Mate, MateCode, MateKind, MateKinds, MateParameterError, MateReference, Side,
};
pub use occurrence::{Member, Occurrence, OccurrencePath, OccurrenceReference, Occurrences, Origin, Resolved};
pub use place::MateSettings;
pub use pose::Pose;
pub use solve::{Anchor, ComponentState, MateSolution, MateStatus, SolveRequest};
pub use surroundings::{Neighbour, SketchLink, Surroundings};
