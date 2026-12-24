//! What a refused edit names. The user sees the sketch as it was before the edit, so a refusal names objects of that
//! one, or a constraint the edit was to add. What a tool of the edit made beside that, e.g. the distances of a chamfer
//! or the point that keeps an extended line on its target, is not there after the refusal.

use pm_naming::Name;

use crate::edit::SketchEdit;
use crate::error::SketchError;
use crate::followed::{Collapse, collapse};
use crate::sketch::Sketch;
use crate::solve::Solved;

impl Sketch {
    /// Why the edits `edits` of this sketch are refused although `work`, the sketch with them, has the solution
    /// `solved`: an entity of the user that has a size in `work` has none there ([`collapse`]).
    ///
    /// # Parameters
    /// - `created`: per edit the names of what it created.
    ///
    /// # Returns
    /// [`SketchError::Overconstrained`] with the constraints that hold the size at nothing together: they contradict
    /// each other for an entity of any size. [`SketchError::Degenerate`] with the entity if one does so alone, e.g. a
    /// length of 0, if the user does not see one of them ([`Sketch::is_seen`]) or if none is found. None if every
    /// entity keeps a size.
    ///
    /// # Preconditions
    /// `solved` is a solution of `work`.
    ///
    /// # Cost
    /// That of [`collapse`].
    pub(crate) fn collapsing(
        &self,
        work: &Sketch,
        solved: &Solved,
        edits: &[SketchEdit],
        created: &[Vec<Name>],
    ) -> Option<SketchError> {
        let Collapse { entity, held_by } = collapse(work, &solved.sketch, &solved.system)?;
        let mut names: Vec<Name> = held_by.into_iter().map(|c| work.constraint(c).name.clone()).collect();
        names.sort();
        let is_told = names.len() > 1 && names.iter().all(|name| self.is_seen(name, edits, created));
        Some(match is_told {
            true => SketchError::Overconstrained(names),
            false => SketchError::Degenerate(work.entity(entity).name.clone()),
        })
    }

    /// Whether the user sees the constraint `name` while `edits` are refused: it is one of this sketch, or one the
    /// edits were to add as such.
    ///
    /// # Cost
    /// O(log n), and O(edits) for a constraint that is not of this sketch.
    fn is_seen(&self, name: &Name, edits: &[SketchEdit], created: &[Vec<Name>]) -> bool {
        let is_added = |(edit, created): (&SketchEdit, &Vec<Name>)| {
            matches!(edit, SketchEdit::AddConstraint { .. }) && created.contains(name)
        };
        self.object(name).is_ok() || edits.iter().zip(created).any(is_added)
    }
}
