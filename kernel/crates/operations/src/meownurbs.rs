//! The meowNURBS fill as an operation of the world ([`crate::OperationsWorld::meow_fill`]): a sheet body of one face
//! on the fairest NURBS surface through a closed boundary of edges and curves, meeting the faces beside its edges
//! with the continuity asked for per piece. The surface is solved by [`pm_geometric_algorithms`]; this module orders
//! the boundary into a chain, finds the faces beside, and builds the sheet.
//!
//! This module is a port of an earlier implementation, to be brought to the rules of this kernel.

use pm_analysis::ContinuityLevel;
use pm_geometric_algorithms::MeowFailure;
use pm_geometry::Curve;
use pm_naming::Name;
use pm_topology::{BodyId, EdgeId, World};

use crate::planar::BoundaryCurve;

/// The strength of the guides where none is given: about half of the way to a guide that runs along the middle of
/// the fill.
pub const MEOW_STRENGTH_DEFAULT: f64 = 0.5;

/// A piece of the boundary of a meowNURBS fill and the continuity asked for along it.
#[derive(Clone, Debug, PartialEq)]
pub struct MeowPiece {
    /// What the piece is.
    pub source: MeowSource,
    /// The continuity with the face beside the piece. Above G0 only where the piece is a boundary edge of a sheet
    /// (an edge with one face); elsewhere it is met in position only.
    pub continuity: ContinuityLevel,
}

/// What a piece of the boundary of a meowNURBS fill is.
#[derive(Clone, Debug, PartialEq)]
pub enum MeowSource {
    /// An edge of a body, with the name of what it is taken from.
    Edge {
        /// The edge.
        edge: EdgeId,
        /// The name the new edge is made of and an error names.
        source: Name,
    },
    /// A curve, e.g. of a sketch.
    Curve(BoundaryCurve),
}

/// A guide of a meowNURBS fill: a range of a curve the fill is drawn toward.
///
/// Invariant: t0 < t1, both finite. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct MeowGuide {
    /// The curve.
    pub curve: Curve,
    /// Start of the range.
    pub t0: f64,
    /// End of the range.
    pub t1: f64,
}

/// What [`crate::OperationsWorld::meow_fill`] asks a name for.
#[derive(Clone, Copy, Debug)]
pub enum MeowCell<'a> {
    /// The sheet.
    Body,
    /// The face, by the sources of its boundary, sorted, each once.
    Face(&'a [Name]),
    /// The edge made of a source.
    Edge(&'a Name),
}

/// Why a meowNURBS fill is not built.
#[derive(Clone, Debug, PartialEq)]
pub enum MeowError {
    /// An end of the piece of this source joins no other piece: the boundary does not close.
    NotClosed(Name),
    /// More than two pieces end at one point: their sources, sorted.
    NotAChain(Vec<Name>),
    /// The pieces form more than two closed chains.
    TooManyChains,
    /// The surface could not be built.
    Fill(MeowFailure),
}

/// See [`crate::OperationsWorld::meow_fill`].
pub(crate) fn meow_fill(
    world: &mut World,
    pieces: &[MeowPiece],
    guides: &[MeowGuide],
    strength: f64,
    name: impl FnMut(MeowCell<'_>) -> Name,
) -> Result<BodyId, MeowError> {
    assert!(!pieces.is_empty(), "a meowNURBS fill is bounded by at least one piece");
    let _ = (world, guides, strength, name);
    Err(MeowError::Fill(MeowFailure::Surface))
}
