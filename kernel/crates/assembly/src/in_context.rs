//! Values a part takes from the assembly around it while it is edited in context: a plane on a face of another
//! occurrence enters the part as a fixed construction plane, a value, never a reference; the root assembly records
//! where it came from and refreshes it when asked.

use pm_features::{
    Feature, FeatureError, FeaturesReference, Need, Part, PlaneChoice, PlaneDefinition, PlaneFeature, ReferenceError,
};
use pm_naming::{Name, Reference, Token};
use pm_numerics::Vec3;

use crate::assembly::InContextLink;
use crate::definition::{Content, DefinitionId};
use crate::derive::First;
use crate::document::AssemblyDocument;
use crate::error::AssemblyError;
use crate::occurrence::{OccurrencePath, OccurrenceReference};
use crate::pose::Pose;

impl AssemblyDocument {
    /// The part definition at the end of `path` from the root and its pose: the occurrence a part is edited in
    /// context from.
    ///
    /// # Errors
    /// Those of the walk ([`AssemblyDocument::resolve`]); [`AssemblyError::NotAPart`] for an assembly or a mirror
    /// image.
    pub fn part_occurrence(&self, path: &OccurrencePath) -> Result<(DefinitionId, Pose), AssemblyError> {
        let (definition, pose) = self.walk(self.root(), path, First::Member)?;
        match self.definition(definition).content {
            Content::Part(_) => Ok((definition, pose)),
            Content::Assembly(_) | Content::Mirror { .. } => Err(AssemblyError::NotAPart { path: path.clone() }),
        }
    }

    /// The plane of `source` in the frame of the occurrence `edited` (pose `pose`): a point and the unit normal.
    fn plane_value(&self, source: &OccurrenceReference, pose: &Pose) -> Result<(Vec3, Vec3), AssemblyError> {
        let reference = source.reference.clone().ok_or_else(|| AssemblyError::Reference {
            path: source.path.clone(),
            error: ReferenceError::WrongKind,
        })?;
        let resolved = self.resolve(
            &OccurrenceReference {
                path: source.path.clone(),
                reference: None,
            },
            Need::One,
        )?;
        let state = resolved.state.ok_or_else(|| AssemblyError::NotAPart {
            path: source.path.clone(),
        })?;
        let resolve = |r: &Reference| r.resolve(state, Need::One).map_err(|e| FeatureError::Reference(0, e));
        let chosen = PlaneChoice::On(reference)
            .chosen(state, resolve)
            .map_err(|error| AssemblyError::Reference {
                path: source.path.clone(),
                error: match error {
                    FeatureError::Reference(_, error) => error,
                    _ => ReferenceError::WrongKind,
                },
            })?;
        let into = pose.inverse();
        let point = into.apply_point(resolved.pose.apply_point(chosen.origin));
        let normal = into.apply_direction(resolved.pose.apply_direction(chosen.normal));
        Ok((point, normal))
    }

    /// Adds to the part edited from the occurrence `edited`, at its rollback marker, a fixed construction plane with
    /// the plane of `source` (a planar face or a construction plane of another occurrence) in the part's frame, and
    /// records the link in the root assembly. A sketch drawn on it lies where the face lies.
    ///
    /// # Returns
    /// The name of the plane feature.
    ///
    /// # Errors
    /// [`AssemblyError::InContextItself`] if `source` lies in the edited occurrence; those of
    /// [`AssemblyDocument::part_occurrence`] for `edited`; those of [`AssemblyDocument::resolve`] for `source`, and
    /// [`AssemblyError::Reference`] with [`ReferenceError::WrongKind`] for an object that gives no plane.
    pub fn add_in_context_plane(
        &mut self,
        edited: &OccurrencePath,
        source: &OccurrenceReference,
    ) -> Result<Name, AssemblyError> {
        if source.path.starts_with(edited) {
            return Err(AssemblyError::InContextItself);
        }
        let (definition, pose) = self.part_occurrence(edited)?;
        let (point, normal) = self.plane_value(source, &pose)?;
        let mut part = self.definition(definition).part().expect("checked above").clone();
        let name = part.new_feature_name(Token::Plane);
        let plane = PlaneFeature::new(name.clone(), PlaneDefinition::Fixed { point, normal }, false);
        part.insert(Feature::Plane(plane));
        self.set_part(definition, part)?;
        self.root_mut().links_mut().push(InContextLink {
            definition,
            feature: name.clone(),
            source: source.clone(),
            edited_from: edited.clone(),
        });
        Ok(name)
    }

    /// Takes the value of every in-context link of the part `definition` again from its source at the current
    /// poses, in the frame of the occurrence it was edited from, and writes the new values into the part as one edit,
    /// which every occurrence of the part shares.
    ///
    /// # Returns
    /// Per link whose source or occurrence no longer resolves, or whose feature the part no longer has,
    /// [`AssemblyError::InContextLost`]; its value stays.
    ///
    /// # Errors
    /// [`AssemblyError::NotAPartDefinition`] if `definition` is no part of the document.
    pub fn update_in_context(&mut self, definition: DefinitionId) -> Result<Vec<AssemblyError>, AssemblyError> {
        let mut part: Part = self
            .find(definition)
            .and_then(|d| d.part())
            .ok_or(AssemblyError::NotAPartDefinition { definition })?
            .clone();
        let links: Vec<InContextLink> = self
            .root_assembly()
            .links()
            .iter()
            .filter(|l| l.definition == definition)
            .cloned()
            .collect();
        let mut lost = Vec::new();
        let mut changed = false;
        for link in links {
            let value = self
                .part_occurrence(&link.edited_from)
                .and_then(|(_, pose)| self.plane_value(&link.source, &pose));
            let at = part.position(&link.feature);
            let (point, normal, at) = match (value, at) {
                (Ok((point, normal)), Some(at)) => (point, normal, at),
                (Err(error), _) => {
                    lost.push(AssemblyError::InContextLost {
                        feature: link.feature,
                        error: Box::new(error),
                    });
                    continue;
                }
                (Ok(_), None) => {
                    lost.push(AssemblyError::InContextLost {
                        error: Box::new(AssemblyError::UnknownName {
                            name: link.feature.clone(),
                        }),
                        feature: link.feature,
                    });
                    continue;
                }
            };
            let old = part.features()[at].clone();
            let Feature::Plane(plane) = &old else {
                unreachable!("an in-context link names a plane feature");
            };
            let mut new = Feature::Plane(PlaneFeature::new(
                link.feature.clone(),
                PlaneDefinition::Fixed { point, normal },
                plane.flip(),
            ));
            new.adopt_settings(&old);
            part.replace(at, new);
            changed = true;
        }
        if changed {
            self.set_part(definition, part)?;
        }
        Ok(lost)
    }
}
