//! The bill of materials and the mass properties of all occurrences: quantities count occurrences that are not
//! suppressed, a row is a definition by its identity.

use std::collections::BTreeMap;
use std::collections::btree_map::Entry;

use pm_analysis::prelude::*;
use pm_analysis::{MassProperties, MeasureError};

use crate::definition::DefinitionId;
use crate::document::AssemblyDocument;
use crate::error::AssemblyError;

/// Which rows a bill of materials has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BomStructure {
    /// Each definition the root places directly, a sub-assembly as one row; quantities at the top level.
    TopLevel,
    /// Each part definition (or mirror image of a part) anywhere; quantities through all levels.
    PartsOnly,
    /// The tree of definitions; per level the occurrences in the parent.
    Indented,
}

/// A row of a bill of materials.
#[derive(Clone, Debug, PartialEq)]
pub struct BomRow {
    /// The depth in the tree: 0 for the rows of the root, 1 for those of a sub-assembly of the root, …
    pub level: u32,
    /// The definition.
    pub definition: DefinitionId,
    /// How many occurrences, as the structure counts them.
    pub quantity: u32,
    /// The volume of the solids of one occurrence, in mm³; none if a body could not be measured.
    pub volume: Option<f64>,
}

/// Per definition the counted occurrences, in the order of their first one.
fn counted(definitions: impl Iterator<Item = DefinitionId>) -> Vec<(DefinitionId, u32)> {
    let mut rows: Vec<(DefinitionId, u32)> = Vec::new();
    for definition in definitions {
        match rows.iter_mut().find(|(d, _)| *d == definition) {
            Some((_, n)) => *n += 1,
            None => rows.push((definition, 1)),
        }
    }
    rows
}

impl AssemblyDocument {
    /// The bill of materials of the root in the structure `structure`: rows in the order of the first occurrence of
    /// their definition in the tree, a definition used at several levels one row, two definitions of the same content
    /// two rows, a mirror image a row of its own; suppressed occurrences are not counted.
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Cost
    /// The occurrences once; the measurement of every body of each part definition counted once.
    pub fn bom(&self, structure: BomStructure) -> Vec<BomRow> {
        let mut volumes = BTreeMap::new();
        let mut row = |level, (definition, quantity)| BomRow {
            level,
            definition,
            quantity,
            volume: self.volume(definition, &mut volumes),
        };
        match structure {
            BomStructure::TopLevel => {
                let members = self.members(self.root()).0;
                counted(members.iter().filter(|m| !m.suppressed).map(|m| m.definition))
                    .into_iter()
                    .map(|c| row(0, c))
                    .collect()
            }
            BomStructure::PartsOnly => {
                let occurrences = self.occurrences().list;
                let parts = occurrences
                    .iter()
                    .filter(|o| !o.suppressed && self.state(o.member.definition).is_some())
                    .map(|o| o.member.definition);
                counted(parts).into_iter().map(|c| row(0, c)).collect()
            }
            BomStructure::Indented => {
                let mut rows = Vec::new();
                self.indented(self.root(), 0, &mut rows);
                rows.into_iter().map(|(level, c)| row(level, c)).collect()
            }
        }
    }

    /// Adds the indented rows of the assembly `at` at `level`.
    fn indented(&self, at: DefinitionId, level: u32, rows: &mut Vec<(u32, (DefinitionId, u32))>) {
        let members = self.members(at).0;
        for c in counted(members.iter().filter(|m| !m.suppressed).map(|m| m.definition)) {
            rows.push((level, c));
            if self.state(c.0).is_none() {
                self.indented(c.0, level + 1, rows);
            }
        }
    }

    /// The volume of the solids of one occurrence of `id`, remembered in `volumes`.
    fn volume(&self, id: DefinitionId, volumes: &mut BTreeMap<DefinitionId, Option<f64>>) -> Option<f64> {
        if let Some(&volume) = volumes.get(&id) {
            return volume;
        }
        let volume = match self.state(id) {
            Some(_) => self.solids(id).ok().map(|s| s.iter().map(|m| m.volume).sum()),
            None => self
                .members(id)
                .0
                .iter()
                .filter(|m| !m.suppressed)
                .map(|m| self.volume(m.definition, volumes))
                .sum(),
        };
        volumes.insert(id, volume);
        volume
    }

    /// The mass properties of the solids of the definition `id` in its coordinates, for density 1.
    fn solids(&self, id: DefinitionId) -> Result<Vec<MassProperties>, MeasureError> {
        let Some(state) = self.state(id) else {
            return Ok(Vec::new());
        };
        let mut solids = Vec::new();
        for &body in state.bodies() {
            solids.extend(state.world().body(body).measure()?.mass);
        }
        Ok(solids)
    }

    /// The mass properties of the solids of all occurrences of the root that are not suppressed, in the root's
    /// coordinates, for density 1: each definition's measured once and carried by the pose of every occurrence.
    ///
    /// # Returns
    /// None if no occurrence has a solid.
    ///
    /// # Errors
    /// [`AssemblyError::Measure`] for the first definition a body of which could not be measured.
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Cost
    /// The measurement of each part definition once, a transform per solid per occurrence.
    pub fn mass_properties(&self) -> Result<Option<MassProperties>, AssemblyError> {
        let mut measured: BTreeMap<DefinitionId, Vec<MassProperties>> = BTreeMap::new();
        let mut all = Vec::new();
        for occurrence in self.occurrences().list.iter().filter(|o| !o.suppressed) {
            let definition = occurrence.member.definition;
            if self.state(definition).is_none() {
                continue;
            }
            let solids = match measured.entry(definition) {
                Entry::Occupied(found) => found.into_mut(),
                Entry::Vacant(slot) => slot.insert(
                    self.solids(definition)
                        .map_err(|error| AssemblyError::Measure { definition, error })?,
                ),
            };
            all.extend(solids.iter().map(|m| m.transformed(occurrence.pose.motion())));
        }
        Ok(MassProperties::combined(&all))
    }
}
