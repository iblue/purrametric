//! The delete face feature: faces removed from their bodies, which leaves sheets ([`OperationsWorld::delete_faces`]),
//! or which the faces around them close, so that each body keeps its kind
//! ([`OperationsWorld::delete_and_patch_faces`]). Every face, edge and vertex that remains keeps its name; a patch
//! adds only the edges and vertices where faces meet that were no neighbours before.

use pm_naming::{EntityKind, Name, Reference};
use pm_operations::PatchError;
use pm_operations::prelude::*;
use pm_topology::FaceId;

use crate::error::{FeatureError, OperationError, OperationFailure, OperationKind};
use crate::feature::FeatureHeader;
use crate::offset_surface::skin_objects;
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;

/// What a delete face feature does with the hole the faces leave.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DeleteFaceOption {
    /// The hole stays: a body that loses a face is a sheet of its other faces.
    Delete,
    /// The faces around the hole grow on their surfaces until they close it: a solid stays a solid, a sheet a sheet.
    Patch,
}

/// Faces removed from their bodies.
///
/// Invariant: at least one reference. Established by [`DeleteFaceFeature::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct DeleteFaceFeature {
    header: FeatureHeader,
    faces: Vec<Reference>,
    option: DeleteFaceOption,
}

impl DeleteFaceFeature {
    /// The feature named `name` (e.g. DeleteFace 1, drawn with [`crate::Part::new_feature_name`]), not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `faces`: references to the faces to remove, of solids or sheets.
    /// - `option`: whether the hole they leave stays or is patched.
    ///
    /// # Returns
    /// The feature; nothing is resolved or checked before it regenerates.
    ///
    /// # Preconditions
    /// At least one reference.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{DeleteFaceFeature, DeleteFaceOption};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let name = Name::numbered(None, Token::DeleteFace, 1);
    /// let top = Name::created(Name::numbered(None, Token::Extrude, 1), Token::End, Vec::new());
    /// let faces = vec![Reference::restore(EntityKind::Face, top)];
    /// let feature = DeleteFaceFeature::new(name.clone(), faces, DeleteFaceOption::Patch);
    /// assert_eq!(feature.header().name(), &name);
    /// assert_eq!((feature.faces().len(), feature.option()), (1, DeleteFaceOption::Patch));
    /// ```
    pub fn new(name: Name, faces: Vec<Reference>, option: DeleteFaceOption) -> DeleteFaceFeature {
        assert!(!faces.is_empty(), "a delete face feature removes at least one face");
        DeleteFaceFeature {
            header: FeatureHeader::new(name),
            faces,
            option,
        }
    }

    /// Whether the hole the faces leave stays or is patched.
    pub fn option(&self) -> DeleteFaceOption {
        self.option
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
    /// 2. **Removing** the faces from their bodies, by the option:
    ///    - [`DeleteFaceOption::Delete`] ([`OperationsWorld::delete_faces`]): a body that loses a face is a sheet of
    ///      its other faces from then on, a sheet per piece where they share no edge any more, and a body that loses
    ///      all its faces is gone.
    ///    - [`DeleteFaceOption::Patch`] ([`OperationsWorld::delete_and_patch_faces`]): the faces around the hole grow
    ///      on their surfaces and its edges along their curves until they close it; the body keeps its kind.
    /// 3. **Naming** at the end of the feature, as for every feature: every face, edge and vertex that remains keeps
    ///    its name, also the edges that have become the boundary of a sheet; the pieces of a body, which all carry its
    ///    name, are told apart there, and the edges and vertices where faces of a patch meet anew are named there.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a face that does not resolve; for a patch [`FeatureError::Operation`] with the
    /// error of the operation and the face or edge it names: faces around a deleted face that do not close it, a
    /// deleted face at the boundary of a sheet, a shape whose patch is not built, a face that grows through another,
    /// a surface or an edge that cannot grow as far as needed.
    ///
    /// # Cost
    /// The resolutions, and the operation: for a delete per removed face O(its lanes), per body of them O(faces of
    /// the world + lanes of the body); for a patch that of [`OperationsWorld::delete_and_patch_faces`], about the
    /// objects of the bodies.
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
        match self.option {
            DeleteFaceOption::Delete => {
                ctx.operation(OperationKind::DeleteFaces, |world| world.delete_faces(&faces));
                Ok(())
            }
            DeleteFaceOption::Patch => ctx
                .operation(OperationKind::DeleteAndPatchFaces, |world| {
                    world.delete_and_patch_faces(&faces)
                })
                .map(|_| ())
                .map_err(|error| {
                    let world = ctx.state().world();
                    let objects: Vec<Name> = match error {
                        PatchError::DoesNotClose(face) | PatchError::OpenWound(face) | PatchError::NotCovered(face) => {
                            world.face_name(face).into_iter().collect()
                        }
                        PatchError::Crosses(a, b) => {
                            [world.face_name(a), world.face_name(b)].into_iter().flatten().collect()
                        }
                        PatchError::Skin(skin) => skin_objects(world, skin),
                    };
                    FeatureError::Operation(OperationFailure {
                        operation: OperationKind::DeleteAndPatchFaces,
                        error: OperationError::Patch(error),
                        objects,
                        position: None,
                    })
                }),
        }
    }
}
