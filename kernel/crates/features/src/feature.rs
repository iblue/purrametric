//! The features of a part: a closed enum of the kinds that exist.

use pm_naming::{Name, Token};

use crate::error::FeatureError;
use crate::extrude::ExtrudeFeature;
use crate::reference::Reference;
use crate::regeneration::Regeneration;
use crate::sketch_feature::SketchFeature;

/// A feature: a description (parameters and references, no geometry) that translates itself into calls of
/// operations when it regenerates. Every feature has a name of kind and number, e.g. Extrude 1, drawn once with
/// [`crate::Part::new_feature_name`] and never changed.
///
/// A closed enum, not a trait object: the features are part of the kernel and their set is known, so every place that
/// handles them (regeneration, the mapping to the protocol, saving and opening a file) matches exhaustively and is
/// reported by the compiler when a feature joins; serialization in the layer above maps every variant without a
/// registry or downcasting; cloning and comparing are derived; dispatch is a `match`, no vtable. Rejected: a trait
/// `Feature` with boxed implementations, which needs a registry of kinds and type-erased cloning to be saved, and a
/// downcast wherever the application needs the parameters of a kind.
///
/// Only the features that exist are present; Boolean and Fillet come with their operations.
#[derive(Clone, Debug)]
pub enum Feature {
    /// A sketch in a plane.
    Sketch(SketchFeature),
    /// Regions of a sketch extruded.
    Extrude(ExtrudeFeature),
}

impl Feature {
    /// The name, e.g. Extrude 1.
    pub fn name(&self) -> &Name {
        match self {
            Feature::Sketch(f) => f.name(),
            Feature::Extrude(f) => f.name(),
        }
    }

    /// The kind of feature, the token of its name.
    pub fn kind(&self) -> Token {
        match self {
            Feature::Sketch(_) => Token::Sketch,
            Feature::Extrude(_) => Token::Extrude,
        }
    }

    /// True if the feature is suppressed: it acts like a feature that does nothing.
    pub fn is_suppressed(&self) -> bool {
        match self {
            Feature::Sketch(f) => f.is_suppressed(),
            Feature::Extrude(f) => f.is_suppressed(),
        }
    }

    /// Suppresses the feature or brings it back.
    pub fn set_suppressed(&mut self, suppressed: bool) {
        match self {
            Feature::Sketch(f) => f.set_suppressed(suppressed),
            Feature::Extrude(f) => f.set_suppressed(suppressed),
        }
    }

    /// Takes over what the user set on `old` apart from its parameters: whether it is suppressed and, from one sketch
    /// feature to another, whether its sketch is hidden. Fills a gap: a feature built anew from changed parameters
    /// (or an edited sketch) keeps these settings of the feature it replaces.
    pub fn adopt_settings(&mut self, old: &Feature) {
        self.set_suppressed(old.is_suppressed());
        if let (Feature::Sketch(new), Feature::Sketch(old)) = (self, old) {
            new.set_hidden(old.is_hidden());
        }
    }

    /// Every reference of the feature, in a fixed order, for reordering and refreshing.
    ///
    /// Deviation: a list of borrows instead of a borrowed array, because the references of a feature lie in different
    /// parameters (the regions and the end conditions of an extrusion), not in one array.
    ///
    /// # Cost
    /// One allocation of a pointer per reference.
    pub fn references(&self) -> Vec<&Reference> {
        match self {
            Feature::Sketch(f) => f.references(),
            Feature::Extrude(f) => f.references(),
        }
    }

    /// The references, to refresh them; the same order as [`Feature::references`].
    pub fn references_mut(&mut self) -> Vec<&mut Reference> {
        match self {
            Feature::Sketch(f) => f.references_mut(),
            Feature::Extrude(f) => f.references_mut(),
        }
    }

    /// The names of the features the references of this feature name, sorted, without duplicates: the features it
    /// must stay behind.
    ///
    /// # Cost
    /// O(nodes of the names of the references).
    pub fn depends_on(&self) -> Vec<Name> {
        let mut features: Vec<Name> = self.references().iter().flat_map(|r| r.name().features()).collect();
        features.sort();
        features.dedup();
        features
    }

    /// Resolves the references through `ctx`, calls operations and enters the result into the state of `ctx`; every
    /// new face gets its name from the feature.
    ///
    /// # Errors
    /// The failure of the feature, see the variants.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        match self {
            Feature::Sketch(f) => f.regenerate(ctx),
            Feature::Extrude(f) => f.regenerate(ctx),
        }
    }
}
