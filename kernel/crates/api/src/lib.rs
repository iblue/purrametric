//! The API of the kernel: the [`Session`] that holds a part for one UI, and the mapping between the kernel and the
//! protocol.
//!
//! A transport (the kernel in a web worker, the native debug server, a desktop app) creates one session per UI and
//! hands it every request as JSON; the session answers with the envelope of the reply. The session holds the part,
//! its history, the open sketch, the names it sent and the views it sent, so that every reply is a change against
//! what the UI already has.
//!
//! The mapping between protocol and kernel lies in one module per area, each the only place of its conversion:
//! [`features`] (parameters, edits, the feature tree), [`sketch`] (operations, the open sketch, sketches in a view),
//! [`views`] (meshes and model views), [`measure`] (what bodies measure), [`names`] (names and their numbers),
//! [`errors`] (every error enum by one convention of codes), [`file`] (the kernel's file format of a part),
//! [`translation`] (the files of the earlier application as documents, and the report of their translation),
//! [`variables`] (the variables of a part and the expressions of its numbers), and [`debug`] (values of the kernel
//! drawn for the debug tools).
//!
//! For its transports the crate re-exports what they implement or pass in: the sink of reproduction files and the
//! version of the kernel; for the part tests, which record the trace of a part, the trace. The native transports host
//! their sessions with [`host`].
#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]
// The session holds sketches down to the surfaces of their curves: that it can be sent to another thread is asked through
// more types in each other than the 128 the compiler follows by default.
#![recursion_limit = "256"]

pub mod appearance;
pub mod debug;
pub mod errors;
pub mod evaluate;
pub mod export;
pub mod features;
pub mod file;
mod form;
pub mod host;
pub mod interference;
pub mod measure;
pub mod names;
mod optimization;
pub mod session;
pub mod sketch;
mod sketch_pattern;
mod sketch_sources;
pub mod subd;
pub mod subd_errors;
pub mod subd_view;
pub mod translation;
pub mod variables;
pub mod views;
pub mod xray;

pub use pm_errors::{Bug, BugId};
pub use pm_features::{BugFile, BugSink, KERNEL_VERSION};
pub use pm_trace::{Clock, Stop, StopToken, TraceLevel, TraceRecord, TraceSink, monotonic_clock};
pub use session::{Session, SessionConfig};

/// The default largest deviation of what is drawn from the model, in mm: of the meshes from the surfaces, of the
/// polylines of edges and sketch curves from the curves, of the triangles of regions from their boundary.
///
/// For whoever draws without a view of its own: a request of the UI without a quality (the UI derives the chord from
/// its view, half a pixel, once it has one), the open sketch, the debug tools and the tests. Half a pixel of a part of
/// about 20 mm shown 1000 pixels wide, the finest of the usual views (larger parts and views from further away need
/// less), so that facets and chords stay invisible wherever the drawing is looked at. Depends on the size of typical
/// parts and screens.
pub const DISPLAY_CHORD: f64 = 0.01;

/// The default largest angle between the normals of neighbouring points of a mesh and between the tangents at the ends
/// of a chord of a polyline, in rad, for the same callers as [`DISPLAY_CHORD`]: about 11°, so that a small circle,
/// which the chord alone would draw with a few segments, is drawn with at least 32. The renderer interpolates normals
/// quadratically within a triangle, so a coarser angle than a flat-shaded mesh needs shades smoothly. The UI asks for
/// the same angle with every quality (its own constant, for its renderer); the two change together.
pub const DISPLAY_ANGLE: f64 = 0.2;

#[cfg(test)]
mod tests;
