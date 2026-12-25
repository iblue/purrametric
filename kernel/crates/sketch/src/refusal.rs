//! What a refused edit names. The user sees the sketch as it was before the edit, so a refusal names objects of that
//! one, or a constraint the edit was to add as such. What a tool of the edit made beside that, e.g. the distances of a
//! chamfer or the point that keeps an extended line on its target, is not there after the refusal.

use pm_naming::Name;
use pm_numerics::LINEAR_RESOLUTION;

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
    /// there ([`collapse`]), or gives no curve any more ([`Sketch::lost_curve`]) though it, or what it was cut off,
    /// does in this sketch or in `work`. A bridge of the edits has to give one as well, as nobody drew it. A spline
    /// that is drawn without a curve is there for its points to be moved.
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
    /// That of [`collapse`] and of [`Sketch::lost_curve`], and the curve in both sketches of an entity without one.
    pub(crate) fn collapsing(
        &self,
        work: &Sketch,
        solved: &Solved,
        edits: &[SketchEdit],
        created: &[Vec<Name>],
    ) -> Option<SketchError> {
        let Some(Collapse { entity, held_by }) = collapse(work, self, &solved.sketch, &solved.system) else {
            let has_curve = |sketch: &Sketch, id: EntityId| sketch.entity_curve(id).is_ok();
            let is_bridge = |name: &Name| {
                let mut made = edits.iter().zip(created);
                made.any(|(edit, names)| matches!(edit, SketchEdit::Bridge { .. }) && names.first() == Some(name))
            };
            let lost = solved.sketch.lost_curve(|id| {
                let name = &work.entity(id).name;
                let before = self.entity_id(&self.uncut(name.clone()));
                has_curve(work, id) || before.is_ok_and(|id| has_curve(self, id)) || is_bridge(name)
            })?;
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

    /// Why an edit of this sketch is refused that leads to `with`: a constraint it adds takes the direction of a line
    /// whose ends lie at one place there. A solve measures from whatever direction is left of the line in the last
    /// digits, and the next change of the model gives it another one; where nothing is left, it finds no solution and
    /// the constraint seems to contradict itself.
    ///
    /// # Parameters
    /// - `with`: the solution, or the sketch with the edit in it where that has none.
    ///
    /// # Returns
    /// [`SketchError::NoDirection`] with the first such line, in the order of the constraints; none where every line has
    /// a length. A constraint that is in this sketch already is not asked: its line may have lost its length to a change
    /// of the model, which can be changed back.
    ///
    /// # Cost
    /// O(c · log c) for c constraints, and up to three allocations per constraint the edit adds.
    pub(crate) fn undirected(&self, with: &Sketch) -> Option<SketchError> {
        let has_no_length = |entity: &EntityId| match &with.entity(*entity).geometry {
            EntityGeometry::Line(line) => {
                let [start, end] = [line.start, line.end].map(|p| with.point(p).position);
                start.coincides(end, LINEAR_RESOLUTION)
            }
            _ => false,
        };
        let added = with.constraints().filter(|(_, c)| self.object(&c.name).is_err());
        let line = added.flat_map(|(_, c)| c.constraint.directions()).find(has_no_length)?;
        Some(SketchError::NoDirection(with.entity(line).name.clone()))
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

    /// The refusal `refusal` of the edits `edits` of this sketch as the user can take it, `work` being the sketch with
    /// them: constraints that contradict the others are named with the constraints of this sketch they contradict
    /// ([`contradicted`]), so that the user finds what is in the way. If a tool made one of them in this edit, the user
    /// does not see it ([`Sketch::is_seen`]), and those of this sketch are named alone.
    ///
    /// # Parameters
    /// - `created`: per edit the names of what it created.
    ///
    /// # Returns
    /// [`SketchError::Overconstrained`] with the contradicting constraints, then those they contradict;
    /// [`SketchError::Against`] with the latter where a tool made one of the former; `refusal` itself where none of
    /// this sketch is found, and for every other failure.
    ///
    /// # Cost
    /// That of [`contradicted`] for constraints that contradict each other, else O(1).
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
        let conflicting: Vec<ConstraintId> = work
            .constraints()
            .filter(|(_, constraint)| names.contains(&constraint.name))
            .map(|(id, _)| id)
            .collect();
        let mut held: Vec<Name> = contradicted(work, self, &conflicting)
            .into_iter()
            .map(|id| work.constraint(id).name.clone())
            .filter(|name| self.object(name).is_ok() && !names.contains(name))
            .collect();
        held.sort();
        if names.iter().all(|name| self.is_seen(name, edits, created)) {
            return SketchError::Overconstrained(names.iter().cloned().chain(held).collect());
        }
        held.extend(names.iter().filter(|name| self.object(name).is_ok()).cloned());
        held.sort();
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
