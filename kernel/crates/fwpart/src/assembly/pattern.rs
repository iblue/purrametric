//! An old component pattern is a pattern of the root assembly if every instance is still at the location
//! obtained from its seed. A later mate could move a copy or its seed independently. When the complete layout
//! no longer describes the assembly, the copies are fixed components of the same definitions at the old poses.
//!
//! The old key `<insert>.1@<pattern>.<k>` counts slots along the first direction, then the second, omitting
//! the seed but retaining the numbers of skipped slots. Every seed at each unskipped index must have exactly
//! one located copy. Mates and exploded views resolve the same keys in either representation.

use std::collections::BTreeSet;

use pm_assembly::{ComponentSettings, Incoming, Origin};
use pm_expression::VariableValues;
use pm_features::{PatternLayout, SEED};
use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, classify};
use pm_topology::BodyKind;

use super::{Canonical, Inserted, Translating, displacement, occurrence, placement};
use crate::TranslationError;
use crate::document::OldFeature;
use crate::patterns::skipped;
use crate::planes::world_axis;

impl Translating {
    /// Translates a linear or circular pattern of components and records its members by old copy key.
    /// On failure both the document and the lookup remain unchanged.
    ///
    /// # Preconditions
    /// The document is regenerated with the inserts at their final placements.
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for an inactive pattern, an unsupported seed, variable or layout,
    /// [`TranslationError::Unresolved`] for missing placements or seeds and [`TranslationError::Malformed`]
    /// for invalid placement data. Also the errors of [`OldFeature::unread`].
    ///
    /// # Cost
    /// One trial of the layout, a box comparison and a map entry per copy. For n copies and s seeds the lookups take
    /// O(n log(n + s)) time and O(n + s) space. Independent copies each require one component insertion.
    pub(super) fn pattern(
        &mut self,
        f: &OldFeature<'_>,
        canonical: Canonical<'_>,
        inactive: bool,
    ) -> Result<(), TranslationError> {
        let unsupported = |what: &str| TranslationError::Unsupported(format!("the pattern {}: {what}", f.id()));
        if inactive {
            return Err(unsupported("component patterns cannot be suppressed"));
        }
        let mut seeds = self.pattern_seeds(f)?;
        let (layout, drivers) = f.pattern_layout(&VariableValues::default(), world_axis)?;
        if !drivers.is_empty() {
            return Err(unsupported("a count that follows a variable"));
        }
        let (stride, rows, directions) = match &layout {
            PatternLayout::Linear { first, second, .. } => (
                first.count,
                second.as_ref().map_or(1, |d| d.count),
                1 + usize::from(second.is_some()),
            ),
            PatternLayout::Circular { first, .. } => (first.count, 1, 1),
        };
        let skip = skipped(f);
        let copies = f
            .located()
            .and_then(|l| l.get("copies"))
            .map(|v| {
                v.as_object()
                    .ok_or_else(|| TranslationError::Malformed(format!("the copies of {}", f.id())))
            })
            .transpose()?;
        f.unread()?;

        // Check the size of the located grid before asking the kernel to allocate its instances.
        layout.check().map_err(|e| unsupported(&format!("{e:?}")))?;
        let omitted: BTreeSet<_> = skip.iter().filter(|&&(i, j)| i <= stride && j <= rows).collect();
        let slots = u64::from(stride) * u64::from(rows) - 1 - omitted.len() as u64;
        let expected = slots.checked_mul(seeds.len() as u64);
        let count = copies.map_or(0, serde_json::Map::len);
        if expected != Some(count as u64) {
            return Err(TranslationError::Unresolved(format!("the copy count of {}", f.id())));
        }
        let mut trial = self.document.clone();
        let names = seeds.iter().map(|(name, _)| name.clone()).collect();
        let pattern = trial
            .add_pattern(names, layout, vec![None; directions], skip)
            .map_err(|e| unsupported(&format!("{e:?}")))?;
        let (members, errors) = trial.members(trial.root());
        if !errors.is_empty() {
            return Err(unsupported(&format!("{errors:?}")));
        }
        seeds.sort_unstable_by(|a, b| a.0.cmp(&b.0));
        let mut located = Vec::with_capacity(count);
        let mut agrees = true;
        for member in members {
            let Origin::PatternInstance {
                pattern: owner,
                seed,
                index,
            } = member.origin
            else {
                continue;
            };
            if owner != pattern {
                continue;
            }
            let position = seeds
                .binary_search_by(|(name, _)| name.cmp(&seed))
                .expect("an instance of the new pattern names one of its seeds");
            let unit = &seeds[position].1;
            let k = u64::from(index.1 - SEED.1) * u64::from(stride) + u64::from(index.0 - SEED.0);
            let key = format!("{unit}@{}.{k}", f.id());
            let frame = copies
                .and_then(|table| table.get(&key))
                .ok_or_else(|| TranslationError::Unresolved(format!("the placement of {key} is missing")))?;
            let pose = placement(frame, &key)?;
            let moved = displacement(&self.document, member.definition, &member.pose, &pose);
            match classify(moved, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => {}
                Comparison::Greater => agrees = false,
            }
            located.push((key, member.name, member.definition, pose));
        }
        if !agrees {
            trial = self.document.clone();
            for (_, name, definition, pose) in &mut located {
                *name = trial
                    .insert_component(Incoming::Existing(*definition), *pose, canonical)
                    .map_err(|e| unsupported(&format!("{e:?}")))?;
                trial
                    .set_component(
                        name,
                        ComponentSettings {
                            fixed: Some(true),
                            ..ComponentSettings::default()
                        },
                    )
                    .expect("the component was just inserted");
            }
        }
        let instances = located.into_iter().map(|(key, name, ..)| (key, name)).collect();
        trial.regenerate();
        self.document = trial;
        self.inserts.insert(f.id().to_string(), Inserted::Copies(instances));
        Ok(())
    }

    /// The root components named by the Faces of `bodies` and their old unit keys, in selection order.
    /// Each selected component contributes one seed, even when several Faces name it.
    ///
    /// # Errors
    /// [`TranslationError::Malformed`] for absent bodies or Faces, [`TranslationError::Unresolved`] for a
    /// missing component and [`TranslationError::Unsupported`] unless each seed is a whole single-solid insert.
    fn pattern_seeds(&self, f: &OldFeature<'_>) -> Result<Vec<(Name, String)>, TranslationError> {
        if !f.strings("seeds").is_empty() {
            return Err(TranslationError::Unsupported(
                "a pattern of features in an assembly".into(),
            ));
        }
        let mut seeds = Vec::new();
        for body in f.list("bodies") {
            if body.get("surface").is_some() {
                return Err(TranslationError::Unsupported(
                    "a pattern of sheets in an assembly".into(),
                ));
            }
            let face = body
                .text("face")
                .ok_or_else(|| TranslationError::Malformed(format!("a body of {} without a face", f.id())))?;
            let (path, unit) = occurrence(&self.inserts, face)?;
            let unsupported = || TranslationError::Unsupported(format!("{face} is not a single-solid root insert"));
            let [name] = path.names() else {
                return Err(unsupported());
            };
            if unit.contains('@') {
                return Err(unsupported());
            }
            let component = self.document.component(name).map_err(|_| unsupported())?;
            let state = self.document.state(component.definition).ok_or_else(unsupported)?;
            if component.suppressed || state.bodies_of(BodyKind::Solid).count() != 1 {
                return Err(unsupported());
            }
            if !seeds.iter().any(|(seed, _)| seed == name) {
                seeds.push((name.clone(), unit.to_string()));
            }
        }
        if seeds.is_empty() {
            return Err(TranslationError::Malformed(format!(
                "the pattern {} without bodies",
                f.id()
            )));
        }
        Ok(seeds)
    }
}

#[cfg(test)]
mod tests;
