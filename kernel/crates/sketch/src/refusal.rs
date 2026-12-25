//! What a refused edit names. The user sees the sketch as it was before the edit, so a refusal names objects of that
//! one, or a constraint the edit was to add as such. What a tool of the edit made beside that, e.g. the distances of a
//! chamfer or the point that keeps an extended line on its target, is not there after the refusal.

use pm_naming::Name;

use crate::edit::SketchEdit;
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::followed::{Collapse, collapse, contradicted};
use crate::id::{ConstraintId, EntityId};
use crate::sketch::Sketch;
use crate::solve::Solved;

impl Sketch {
    /// Why the edits `edits` of this sketch are refused although `work`, the sketch with them, has the solution
    /// `solved`: an entity of the user that has a size in this sketch, or a new one that has one in `work`, has none
    /// there ([`collapse`]), or gives no curve any more, on which every condition holds ([`Sketch::lost_curve`]).
    ///
    /// # Parameters
    /// - `created`: per edit the names of what it created.
    ///
    /// # Returns
    /// [`SketchError::Overconstrained`] with the constraints that hold the size at nothing together: they contradict
    /// each other for an entity of any size. [`SketchError::Degenerate`] with the entity if one does so alone, e.g. a
    /// length of 0, if the user does not see one of them ([`Sketch::is_seen`]) or if none is found. None if every
    /// entity keeps a size and its curve.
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
        let Some(Collapse { entity, held_by }) = collapse(work, self, &solved.sketch, &solved.system) else {
            let lost = solved.sketch.lost_curve(work)?;
            return Some(SketchError::Degenerate(lost.clone()));
        };
        let mut names: Vec<Name> = held_by.into_iter().map(|c| work.constraint(c).name.clone()).collect();
        names.sort();
        let is_told = names.len() > 1 && names.iter().all(|name| self.is_seen(name, edits, created));
        Some(match is_told {
            true => SketchError::Overconstrained(names),
            false => SketchError::Degenerate(work.entity(entity).name.clone()),
        })
    }

    /// Why an edit of this Surface Sketch is refused although `solved`, the sketch with it, is a solution: a curve
    /// comes to lie over itself, longer than the way around the Faces ([`Sketch::curve_over_itself`]), so that the
    /// sketch has no regions with it. Construction geometry bounds no region and is not asked.
    ///
    /// # Returns
    /// [`SketchError::OverlapsItself`] with the first such curve; none where every one lay over itself in this sketch
    /// already, e.g. after a drag or since its Faces became smaller, or is a piece of one that did.
    ///
    /// # Cost
    /// That of [`Sketch::curve_over_itself`] per entity.
    pub(crate) fn winding(&self, solved: &Sketch) -> Option<SketchError> {
        solved.turn_motion()?;
        let over_itself = |sketch: &Sketch, id: EntityId| match sketch.entity(id).construction {
            true => None,
            false => sketch.curve_over_itself(id),
        };
        solved.own_entities().find_map(|(id, entity)| {
            let curve = over_itself(solved, id)?;
            let before = self.entity_id(&self.uncut(entity.name.clone())).ok();
            let was = before.is_some_and(|id| over_itself(self, id).is_some());
            (!was).then_some(SketchError::OverlapsItself(curve))
        })
    }

    /// Why an edit of this sketch is refused although `solved`, the sketch with it, is a solution: a spline that had a
    /// curve has none there, or a bridge of the edit has none, as nothing says that it is regular
    /// ([`Sketch::entity_curve`]). It turns back in a point, e.g. where its ends are asked to run along one line against
    /// each other. A spline that is drawn so, or that a drag has left so, is there for its points to be moved; and
    /// without an edit, as when a drag is let go, there is nothing to refuse.
    ///
    /// # Parameters
    /// - `created`: per edit the names of what it created.
    ///
    /// # Returns
    /// [`SketchError::Degenerate`] with the first such spline, the one of this sketch if it is a piece of one.
    ///
    /// # Cost
    /// The curves of the splines in both sketches.
    pub(crate) fn uncurving(
        &self,
        solved: &Sketch,
        edits: &[SketchEdit],
        created: &[Vec<Name>],
    ) -> Option<SketchError> {
        let has_curve = |sketch: &Sketch, id: EntityId| sketch.entity_curve(id).is_ok();
        let is_bridge = |name: &Name| {
            let made = edits.iter().zip(created);
            made.into_iter()
                .any(|(edit, names)| matches!(edit, SketchEdit::Bridge { .. }) && names.first() == Some(name))
        };
        let splines = solved.own_entities().filter(|(_, e)| {
            !edits.is_empty()
                && matches!(
                    e.geometry,
                    EntityGeometry::InterpolatingSpline(_) | EntityGeometry::ControlPointSpline(_)
                )
        });
        splines.into_iter().find_map(|(id, entity)| {
            if has_curve(solved, id) {
                return None;
            }
            let before = self.uncut(entity.name.clone());
            let had = self.entity_id(&before).is_ok_and(|id| has_curve(self, id));
            (had || is_bridge(&entity.name)).then_some(SketchError::Degenerate(before))
        })
    }

    /// The refusal `refusal` of the edits `edits` of this sketch as the user can take it, `work` being the sketch with
    /// them. Constraints that contradict the others are named as they are if the user sees all of them
    /// ([`Sketch::is_seen`]). If a tool made one of them in this edit, the refusal names the constraints of this sketch
    /// they contradict instead ([`contradicted`]).
    ///
    /// # Parameters
    /// - `created`: per edit the names of what it created.
    ///
    /// # Returns
    /// [`SketchError::Against`] with those constraints where a tool made one of the contradicting ones;
    /// `refusal` itself where it did not, where none of this sketch is found, and for every other failure.
    ///
    /// # Cost
    /// O(1) where it stays as it is, else that of [`contradicted`].
    pub(crate) fn told(
        &self,
        refusal: SketchError,
        work: &Sketch,
        edits: &[SketchEdit],
        created: &[Vec<Name>],
    ) -> SketchError {
        let SketchError::Overconstrained(names) = &refusal else {
            return refusal;
        };
        if names.iter().all(|name| self.is_seen(name, edits, created)) {
            return refusal;
        }
        let conflicting: Vec<ConstraintId> = work
            .constraints()
            .filter(|(_, constraint)| names.contains(&constraint.name))
            .map(|(id, _)| id)
            .collect();
        let mut held: Vec<Name> = contradicted(work, self, &conflicting)
            .into_iter()
            .map(|id| work.constraint(id).name.clone())
            .chain(names.iter().cloned())
            .filter(|name| self.object(name).is_ok())
            .collect();
        held.sort();
        held.dedup();
        match held.is_empty() {
            true => refusal,
            false => SketchError::Against(held),
        }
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
