//! The delete body feature: bodies removed from the part, solids or sheets, e.g. a sheet that was only the end of an
//! extrusion or the tool of a cut.

use pm_naming::{Name, Reference};

use crate::error::FeatureError;
use crate::feature::FeatureHeader;
use crate::regeneration::Regeneration;

/// Bodies removed from the part.
///
/// Invariant: at least one reference. Established by [`DeleteBodyFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct DeleteBodyFeature {
    header: FeatureHeader,
    bodies: Vec<Reference>,
}

impl DeleteBodyFeature {
    /// The feature named `name` (e.g. DeleteBody 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `bodies`: references to the bodies to remove, solids or sheets.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference.
    ///
    /// # Examples
    /// ```
    /// use pm_features::DeleteBodyFeature;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::DeleteBody, 1);
    /// let body = Name::created(Name::numbered(None, Token::Extrude, 1), Token::Body, Vec::new());
    /// let feature = DeleteBodyFeature::new(name.clone(), vec![Reference::restore(EntityKind::Body, body)]);
    /// assert_eq!(feature.header().name(), &name);
    /// assert_eq!(feature.bodies().len(), 1);
    /// ```
    pub fn new(name: Name, bodies: Vec<Reference>) -> DeleteBodyFeature {
        assert!(!bodies.is_empty(), "a delete body feature removes at least one body");
        DeleteBodyFeature {
            header: FeatureHeader::new(name),
            bodies,
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The writing access to the header.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// The references to the bodies to remove, each resolved with [`crate::Need::Many`] (the pieces of a body split
    /// later go together).
    pub fn bodies(&self) -> &[Reference] {
        &self.bodies
    }

    /// The references: the bodies.
    pub fn references(&self) -> Vec<&Reference> {
        self.bodies.iter().collect()
    }

    /// Replaces reference number `index` in the order of [`DeleteBodyFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        *self
            .bodies
            .get_mut(index)
            .unwrap_or_else(|| panic!("the delete body feature has no reference at {index}")) = reference;
    }

    /// Regenerates the feature: the bodies resolved by the common rules ([`Regeneration::resolve_bodies`]) and removed
    /// from the world with everything of theirs ([`pm_topology::World::remove_body`]). The other bodies stay as they
    /// are, with their names; a part may be left without a body.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a body that does not resolve.
    ///
    /// # Cost
    /// The resolutions; per body O(faces of the world) to find its faces plus O(its lanes).
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let bodies = ctx.resolve_bodies(0..self.bodies.len())?;
        for (_, body) in bodies {
            ctx.state_mut().world_mut().remove_body(body);
        }
        Ok(())
    }
}
