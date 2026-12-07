//! Sharpness: edges get a semi-sharp crease.

use std::cmp::Ordering;

use pm_numerics::compare_exact;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::CageEdgeId;
use crate::ops::Outcome;
use crate::ops::support::{distinct, moved, require_edges};
use crate::sharpness::Sharpness;
use crate::source::GeometrySource;

/// The parameters of the tool Sharpness: the edges get a semi-sharp crease of a number of refinement steps.
///
/// A number above 0 and up to [`SHARPNESS_MAX`](crate::SHARPNESS_MAX) makes the edges `Semi`; 0 makes them smooth. The
/// maximum is a semi-sharp edge of that sharpness, not a `Crease`: use Crease for an edge that is sharp for ever.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It changes tags only.
#[derive(Clone, Debug, PartialEq)]
pub struct SharpnessParameters {
    /// The edges; repeats count once. At least one.
    pub edges: Vec<CageEdgeId>,
    /// The sharpness in refinement steps: 0 to [`SHARPNESS_MAX`](crate::SHARPNESS_MAX).
    pub steps: f32,
}

/// Runs the tool Sharpness. The edges are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the edges and the sharpness.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the edges.
///
/// # Errors
/// [`CageError::TooFewElements`] for no edge; [`CageError::ValueOutOfRange`] with [`Parameter::Sharpness`] for a
/// number that is not finite, negative, or above the maximum.
///
/// # Cost
/// O(size of the set log elements).
pub(crate) fn run(
    cage: &Cage,
    parameters: &SharpnessParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    require_edges(cage, &parameters.edges);
    let edges = distinct(&parameters.edges);
    if edges.is_empty() {
        return Err(CageError::TooFewElements { needed: 1 });
    }
    let given = parameters.steps;
    let smooth = given.is_finite()
        && compare_exact(f64::from(given), 0.0, "0 steps is the tag Smooth, given as exactly 0") == Ordering::Equal;
    let sharpness = if smooth {
        Sharpness::Smooth
    } else {
        Sharpness::semi(given).ok_or(CageError::ValueOutOfRange(Parameter::Sharpness))?
    };
    let mut builder = CageBuilder::new(cage);
    for &edge in &edges {
        builder.set_sharpness(edge, sharpness);
    }
    moved(
        builder.finish().cage,
        Elements::default(),
        Elements {
            edges,
            ..Elements::default()
        },
    )
}
