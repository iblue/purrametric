//! The import feature: the solids and sheets of a STEP file as new bodies of the part. The feature holds the text of
//! the file, so that the part is whole without it; a file gives bodies, not a history, so nothing of the bodies refers
//! back to a parameter of the feature.
//!
//! | The file | Creates |
//! |---|---|
//! | a solid (`MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`) | a solid |
//! | a shell of a surface model or an open or closed shell on its own | a sheet |
//! | several of them | a body for each, the solids first, each in the order of the file |
//! | none | fails ([`StepError::NoBody`]) |
//!
//! What the reader takes and refuses is that of [`read_step`]. The feature has no references, consumes nothing and
//! creates only new bodies. It is mirrored, patterned and transformed as a body; regenerated anew in the copy of a
//! pattern or the image of a mirror it imports the file again and moves its bodies by the motion of the copy
//! ([`ImportFeature::moved`]).

use std::sync::Arc;

use pm_analysis::DeepCheckError;
use pm_exchange::{ImportCell, StepError, read_step};
use pm_naming::{FIRST_NUMBER, Name, Token};
use pm_numerics::Transform;

use crate::error::{FeatureError, OperationKind};
use crate::feature::FeatureHeader;
use crate::regeneration::Regeneration;
use crate::transform::image_failure;

/// Why an import feature creates no bodies. Every case is a property of the file, not a bug of the kernel.
#[derive(Clone, Debug, PartialEq)]
pub enum ImportFailure {
    /// The reader refuses the file ([`read_step`]): its syntax, an entity it does not support, its units, no body, or
    /// geometry that does not meet at its edges within the largest local tolerance.
    Step(StepError),
    /// A body the file describes fails the full check of the kernel at the end of the feature
    /// ([`AnalysisWorld::deep_check`]), e.g. faces that are not oriented alike: the file describes no valid body.
    Invalid {
        /// The index of the body in the file: the solids, then the sheets, each in the order of the file.
        body: usize,
        /// What the check found, for the developer: its objects are IDs of the world the file was read into, which the
        /// failure does not keep.
        findings: Vec<DeepCheckError>,
    },
}

/// The bodies of a STEP file.
///
/// Invariant: none beyond its fields; whether the text is a STEP file the kernel reads is found when the feature
/// regenerates. The motion is none for a feature of the part and the motion of the copy for a feature regenerated in a
/// copy ([`ImportFeature::moved`]).
///
/// # Cost
/// The header, the name of the file, a pointer to the text and the motion (twelve numbers); the text is shared, so a
/// clone of the list of features (the history of the session) does not copy it.
#[derive(Clone, Debug)]
pub struct ImportFeature {
    header: FeatureHeader,
    file: String,
    text: Arc<str>,
    motion: Option<Transform>,
}

impl ImportFeature {
    /// An import feature named `name` (e.g. Import 1, drawn with [`crate::Part::new_feature_name`]) of the STEP file
    /// `file` with the content `text`, not suppressed.
    ///
    /// # Parameters
    /// - `name`: the name of the feature.
    /// - `file`: the name of the file the text was read from, as the user chose it; shown, never read.
    /// - `text`: the content of the file.
    ///
    /// # Returns
    /// The feature; nothing of the text is read before it regenerates.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    /// use pm_features::ImportFeature;
    /// use pm_naming::{Name, Token};
    ///
    /// let name = Name::numbered(None, Token::Import, 1);
    /// let import = ImportFeature::new(name.clone(), "bracket.step".to_string(), Arc::from("ISO-10303-21;"));
    /// assert_eq!(import.header().name(), &name);
    /// assert_eq!(import.file(), "bracket.step");
    /// ```
    pub fn new(name: Name, file: String, text: Arc<str>) -> ImportFeature {
        ImportFeature {
            header: FeatureHeader::new(name),
            file,
            text,
            motion: None,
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

    /// The name of the file the text was read from.
    pub fn file(&self) -> &str {
        &self.file
    }

    /// The content of the file.
    pub fn text(&self) -> &Arc<str> {
        &self.text
    }

    /// The motion of the copy the feature regenerates in, by which its bodies are moved after they are read; none for
    /// a feature of the part.
    pub fn motion(&self) -> Option<&Transform> {
        self.motion.as_ref()
    }

    /// The feature for its copy under `motion`, a rigid motion or a reflection: the bodies it imports are moved by
    /// `motion` after the motions it had, so that the copy of a copy lies where both take it. The names stay those of
    /// the original; the copy gives them their instance.
    ///
    /// # Parameters
    /// - `motion`: a similarity.
    ///
    /// # Cost
    /// O(1).
    pub fn moved(&mut self, motion: &Transform) {
        self.motion = Some(match &self.motion {
            Some(before) => before.then(motion),
            None => *motion,
        });
    }

    /// Regenerates the feature:
    ///
    /// 1. **The file** is read into the world ([`read_step`]), every body and every face named by its index in the
    ///    file: `Body(Import 1 / Body n)` and `Face(Import 1 / Face n)`, n counted from 1 over the solids, then the
    ///    sheets, each in the order of the file. Edges and vertices are named at the end of the feature, as for every
    ///    feature.
    /// 2. **The motion** of a copy, if there is one, moves every body ([`pm_topology::World::transform_body`]).
    /// 3. **The check:** the bodies are noted as read from the file ([`Regeneration::read_from_file`]), so that the
    ///    full check at the end of the feature, which every feature passes, reports a finding on them as a defect of
    ///    the file: the reader measures the tolerances of what the file gives but does not decide whether its faces
    ///    make a valid body.
    ///
    /// # Errors
    /// [`ImportFailure::Step`] for a file the reader refuses; the failure of [`pm_topology::World::transform_body`] for
    /// a body the motion of a copy has no image of. [`ImportFailure::Invalid`] comes from the end of the feature.
    ///
    /// # Cost
    /// That of [`read_step`], O(bytes of the file) and the import of its bodies, on every regeneration of the feature;
    /// per body of a copy O(its objects) for the motion.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let creator = ctx.creator().clone();
        let feature = ctx.feature().clone();
        let numbered = |role: Token, index: usize| {
            let number = u32::try_from(index)
                .ok()
                .and_then(|i| i.checked_add(FIRST_NUMBER))
                .expect("a file holds fewer objects than u32 counts");
            creator.created(role, vec![Name::numbered(Some(feature.clone()), role, number)])
        };
        let name = |cell: ImportCell| match cell {
            ImportCell::Body(index) => Some(numbered(Token::Body, index)),
            ImportCell::Face(index) => Some(numbered(Token::Face, index)),
            ImportCell::Edge(_) | ImportCell::Vertex(_) => None,
        };
        let bodies = ctx
            .operation(OperationKind::Import, |world| {
                read_step(self.text.as_bytes(), world, name)
            })
            .map_err(|error| FeatureError::Import(ImportFailure::Step(error)))?;
        if let Some(motion) = &self.motion {
            let state = ctx.state_mut();
            for &body in &bodies {
                state
                    .world_mut()
                    .transform_body(body, motion)
                    .map_err(|e| image_failure(state.world(), e))?;
            }
        }
        ctx.read_from_file(bodies);
        Ok(())
    }
}
