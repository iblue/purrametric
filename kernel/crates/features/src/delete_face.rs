//! The delete face feature: faces removed from their bodies, which leaves sheets ([`OperationsWorld::delete_faces`]).
//! It creates nothing: every face, edge and vertex that remains keeps its name.

use pm_naming::{EntityKind, Name, Reference};
use pm_operations::prelude::*;
use pm_topology::FaceId;

use crate::error::{FeatureError, OperationKind};
use crate::feature::FeatureHeader;
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;

/// Faces removed from their bodies.
///
/// Invariant: at least one reference. Established by [`DeleteFaceFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct DeleteFaceFeature {
    header: FeatureHeader,
    faces: Vec<Reference>,
}

impl DeleteFaceFeature {
    /// The feature named `name` (e.g. DeleteFace 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `faces`: references to the faces to remove, of solids or sheets.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference.
    ///
    /// # Examples
    /// ```
    /// use pm_features::DeleteFaceFeature;
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::DeleteFace, 1);
    /// let top = Name::created(Name::numbered(None, Token::Extrude, 1), Token::End, Vec::new());
    /// let feature = DeleteFaceFeature::new(name.clone(), vec![Reference::restore(EntityKind::Face, top)]);
    /// assert_eq!(feature.header().name(), &name);
    /// assert_eq!(feature.faces().len(), 1);
    /// ```
    pub fn new(name: Name, faces: Vec<Reference>) -> DeleteFaceFeature {
        assert!(!faces.is_empty(), "a delete face feature removes at least one face");
        DeleteFaceFeature {
            header: FeatureHeader::new(name),
            faces,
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

    /// The references to the faces to remove, each resolved with [`Need::Many`].
    pub fn faces(&self) -> &[Reference] {
        &self.faces
    }

    /// The references: the faces.
    pub fn references(&self) -> Vec<&Reference> {
        self.faces.iter().collect()
    }

    /// Replaces reference number `index` in the order of [`DeleteFaceFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub(crate) fn set_reference(&mut self, index: usize, reference: Reference) {
        *self
            .faces
            .get_mut(index)
            .unwrap_or_else(|| panic!("the delete face feature has no reference at {index}")) = reference;
    }

    /// Regenerates the feature:
    ///
    /// 1. **Resolving:** every reference with [`Need::Many`] to faces, double hits removed.
    /// 2. **Removing** the faces from their bodies ([`OperationsWorld::delete_faces`]): a body that loses a face is a
    ///    sheet of its other faces from then on, a sheet per piece where they share no edge any more, and a body
    ///    that loses all its faces is gone.
    /// 3. **Naming** at the end of the feature, as for every feature: nothing is new, so every face, edge and vertex
    ///    keeps its name, also the edges that have become the boundary of a sheet; the pieces of a body, which all
    ///    carry its name, are told apart there.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a face that does not resolve.
    ///
    /// # Cost
    /// The resolutions, and the operation: per removed face O(its lanes), per body of them O(faces of the world +
    /// lanes of the body).
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let mut faces: Vec<FaceId> = Vec::new();
        for index in 0..self.faces.len() {
            for hit in ctx.resolve(index, EntityKind::Face, Need::Many)?.hits {
                let Located::Face(face) = hit else {
                    panic!("a reference to a face resolves to faces");
                };
                if !faces.contains(&face) {
                    faces.push(face);
                }
            }
        }
        ctx.operation(OperationKind::DeleteFaces, |world| world.delete_faces(&faces));
        Ok(())
    }
}
