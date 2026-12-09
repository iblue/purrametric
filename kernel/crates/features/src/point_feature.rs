//! The point feature: a construction point, an object of its own with a name (e.g. ConstructionPoint 1), made from
//! objects of the model. Construction planes pass through it as through a vertex or a point of a sketch; it puts the
//! point into the state and leaves the world unchanged.

use std::cmp::Ordering;

use pm_expression::NumberKind;
use pm_geometry::{ChainPiece, CurveChain, MeasuredChain};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{Vec3, compare_exact};

use crate::error::{FeatureError, ParameterError};
use crate::feature::FeatureHeader;
use crate::parameter::{FeatureParameter, NumberSlot};
use crate::reference::Need;
use crate::regeneration::Regeneration;
use crate::state::PointEntry;

/// How a construction point is made. Each construction brings its own references and numbers; the same object (a
/// point with a name) results from all of them.
#[derive(Clone, Debug, PartialEq)]
pub enum PointDefinition {
    /// On a curve, at a share of its length from its start: the share 0.5 is its middle by length, whatever its
    /// parameter does.
    OnCurve {
        /// The curve: an edge, from its start as it runs, an entity of a sketch, from its start, or a construction
        /// curve, the share of the length of the whole chain from its start.
        curve: Reference,
        /// The share of the length from the start of the curve, from 0 (its start) to 1 (its end).
        share: f64,
    },
}

impl PointDefinition {
    /// The kinds of objects [`PointDefinition::OnCurve`] takes.
    pub const CURVE_KINDS: [EntityKind; 3] = [EntityKind::Edge, EntityKind::SketchEntity, EntityKind::Curve];
}

/// A construction point.
///
/// Invariant: none beyond its fields; the share is checked when the feature regenerates, so that one outside [0, 1]
/// is a failure of the feature the user can repair.
///
/// # Cost
/// About 80 bytes: the header, the definition with one reference and a number, a flag.
#[derive(Clone, Debug, PartialEq)]
pub struct PointFeature {
    header: FeatureHeader,
    hidden: bool,
    definition: PointDefinition,
}

impl PointFeature {
    /// A point feature named `name` (e.g. ConstructionPoint 1, drawn with [`crate::Part::new_feature_name`]), not
    /// suppressed and shown.
    pub fn new(name: Name, definition: PointDefinition) -> PointFeature {
        PointFeature {
            header: FeatureHeader::new(name),
            hidden: false,
            definition,
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The header, to suppress the feature or bring it back.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The numbers the point has, to read or write: the share of the length of its curve, a share.
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        match &mut self.definition {
            PointDefinition::OnCurve { share, .. } => {
                vec![(FeatureParameter::Share, NumberSlot::Real(NumberKind::Percent, share))]
            }
        }
    }

    /// True if the point is hidden: the views of the application do not show it. As for a plane, hiding changes no
    /// state, so a hidden point regenerates and planes can pass through it as before.
    pub fn is_hidden(&self) -> bool {
        self.hidden
    }

    /// Hides the point or shows it again.
    pub fn set_hidden(&mut self, hidden: bool) {
        self.hidden = hidden;
    }

    /// How the point is made.
    pub fn definition(&self) -> &PointDefinition {
        &self.definition
    }

    /// The references, in the order the fields of the definition name them.
    pub fn references(&self) -> Vec<&Reference> {
        match &self.definition {
            PointDefinition::OnCurve { curve, .. } => vec![curve],
        }
    }

    /// Replaces reference number `index` in the order of [`PointFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let slot = match (&mut self.definition, index) {
            (PointDefinition::OnCurve { curve, .. }, 0) => curve,
            _ => panic!("a point feature has no reference {index}"),
        };
        *slot = reference;
    }

    /// The point of the definition in the input.
    ///
    /// # Errors
    /// See [`PointFeature::regenerate`].
    ///
    /// # Cost
    /// The resolution of the reference, the length of every piece and the search for the share
    /// ([`MeasuredChain::at_share`]).
    fn position(&self, ctx: &mut Regeneration<'_>) -> Result<Vec3, FeatureError> {
        match &self.definition {
            PointDefinition::OnCurve { share, .. } => {
                let outside = share.is_nan()
                    || compare_exact(
                        *share,
                        0.0,
                        "a share as the user gave it, against the start of the curve",
                    ) == Ordering::Less
                    || compare_exact(*share, 1.0, "a share as the user gave it, against the end of the curve")
                        == Ordering::Greater;
                if outside {
                    return Err(FeatureError::Parameter(ParameterError::ShareOutOfRange {
                        share: *share,
                    }));
                }
                let hit = ctx.resolve_among(0, &PointDefinition::CURVE_KINDS, Need::One)?.hits[0];
                let input = ctx.input();
                let object = || input.name_of(hit);
                let Some(pieces) = input.curve_pieces(hit)? else {
                    return Err(FeatureError::Parameter(ParameterError::NoCurve { object: object() }));
                };
                let chain = CurveChain::new(
                    pieces
                        .into_iter()
                        .map(|piece| ChainPiece::new(piece.curve, piece.t0, piece.t1, false))
                        .collect(),
                    false,
                );
                let unmeasured = |_| FeatureError::Parameter(ParameterError::LengthUnmeasured { object: object() });
                MeasuredChain::new(&chain)
                    .and_then(|measured| measured.at_share(*share))
                    .map_err(unmeasured)
            }
        }
    }

    /// Regenerates the point:
    ///
    /// 1. **Point** by the definition, in the input: [`PointDefinition::OnCurve`] the point where the length of the
    ///    curve from its start is the share of its whole length, over every piece of a construction curve
    ///    ([`crate::State::curve_pieces`], [`MeasuredChain::at_share`]); a share
    ///    below 0, above 1 or not a number is [`ParameterError::ShareOutOfRange`].
    /// 2. **State:** the point joins the points of the state; the world does not change.
    ///
    /// # Errors
    /// [`ParameterError::ShareOutOfRange`]; [`FeatureError::Reference`] with the index of the reference, with
    /// [`crate::ReferenceError::WrongKind`] if it is not of a kind its place takes; [`ParameterError::NoCurve`] for a
    /// point entity of a sketch; [`ParameterError::LengthUnmeasured`] if the length of the curve does not converge;
    /// [`FeatureError::Sketch`] if an entity gives no curve.
    ///
    /// # Cost
    /// The resolution of the reference; O(1) on a line and a circle, otherwise a few dozen lengths of the curve.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let position = self.position(ctx)?;
        ctx.state_mut().push_point(PointEntry {
            name: self.header.name().clone(),
            position,
        });
        Ok(())
    }
}
