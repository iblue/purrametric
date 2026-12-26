//! Copies of points and entities on other turns of a Surface Sketch.
//!
//! Where the Faces of a Surface Sketch go around, its flat repeats every turn by the motion R
//! ([`Sketch::turn_motion`]).
//! A relation may name a point or an entity on another turn: its copy under Rᵏ, with k fixed when the relation is made.
//! The copy is a point or an entity of the sketch ([`TurnCopy`]), made when an edit first names it
//! ([`crate::SketchRef::OnTurn`]) and kept while something uses it:
//!
//! - **A copy point** has unknowns of its own, tied to its original by an equation of the solver (the copy is Rᵏ of
//!   the original), so that entities share it like every point: a line from p to the copy of p one turn on is a ring
//!   around a cylinder.
//! - **A copy entity** has the kind of its original and the copies of its points on its turn (a circle its radius,
//!   which the solver keeps equal; a fixed curve its curve moved by Rᵏ). It has no equations of its own and is
//!   construction: no geometry of the sketch, only what relations name. Its curve is the shadow of the original's.
//!
//! **Settling** ([`Sketch::settle_copies`]), after every batch of edits and every update of the derivations: a copy
//! entity takes the copies of the points of its original again; a copy whose original is gone goes, with what needs
//! it; a copy that nothing uses goes.

use std::collections::BTreeSet;

use pm_naming::Name;
use pm_numerics::Motion2;

use crate::entity::{EntityGeometry, TurnCopy};
use crate::error::SketchError;
use crate::id::{EntityId, SketchObject, SketchPointId};
use crate::sketch::Sketch;

impl Sketch {
    /// The point `of` on `turn` turns from it: itself for turn 0, otherwise its copy there, made if it does not exist
    /// yet (module doc). The copy of a copy is the copy of its original.
    ///
    /// # Errors
    /// [`SketchError::NoOtherTurn`] with the point if the sketch does not go around (no Surface Sketch, or Faces that
    /// form no band).
    ///
    /// # Preconditions
    /// `of` is a point of the sketch.
    ///
    /// # Cost
    /// O(points) to find an existing copy.
    pub(crate) fn point_on_turn(&mut self, of: SketchPointId, turn: i32) -> Result<SketchPointId, SketchError> {
        let (of, turn) = match self.point(of).copy {
            Some(copy) => (copy.of, copy.turn + turn),
            None => (of, turn),
        };
        if turn == 0 {
            return Ok(of);
        }
        let motion = self.motion_of_turn(turn, &self.point(of).name)?;
        let copy = TurnCopy { of, turn };
        if let Some((id, _)) = self.points().find(|(_, p)| p.copy == Some(copy)) {
            return Ok(id);
        }
        let position = self.point(of).position;
        let at = motion.apply(pm_numerics::Vec2::new(position.x, position.y)).with_z(0.0);
        let (id, _) = self.insert_point(at);
        self.set_point_copy(id, copy);
        Ok(id)
    }

    /// The entity `of` on `turn` turns from it: itself for turn 0, otherwise its copy there, made with the copies of
    /// its points if it does not exist yet (module doc). The copy of a copy is the copy of its original.
    ///
    /// # Errors
    /// [`SketchError::NoOtherTurn`] with the entity if the sketch does not go around; [`SketchError::WrongEntityKind`]
    /// for a text or a plane of a frame, which have no copies.
    ///
    /// # Preconditions
    /// `of` is an entity of the sketch.
    ///
    /// # Cost
    /// O(entities + points) to find or make the copies.
    pub(crate) fn entity_on_turn(&mut self, of: EntityId, turn: i32) -> Result<EntityId, SketchError> {
        let (of, turn) = match self.entity(of).copy {
            Some(copy) => (copy.of, copy.turn + turn),
            None => (of, turn),
        };
        if turn == 0 {
            return Ok(of);
        }
        let copy = TurnCopy { of, turn };
        if let Some((id, _)) = self.entities().find(|(_, e)| e.copy == Some(copy)) {
            return Ok(id);
        }
        let geometry = self.copied_geometry(copy)?;
        let name = self.new_entity_name(geometry.token());
        let id = self.insert_entity(name, geometry, true);
        self.set_entity_copy(id, copy);
        Ok(id)
    }

    /// The point or the entity named `name` on `turn` turns from it (see `point_on_turn` and `entity_on_turn`): its own
    /// name for turn 0, otherwise the name of its copy there, made if it does not exist yet. A copy that nothing uses
    /// goes at the next settling, so this is for measuring on another turn outside an edit, e.g. the dimensions that a
    /// pick on another turn allows, on a working copy of the sketch.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object of the sketch; [`SketchError::WrongEntityKind`] with the name for
    /// a constraint or a derivation, which lie on no turn; [`SketchError::NoOtherTurn`] for another turn of a sketch
    /// that does not go around; [`SketchError::WrongEntityKind`] for a text or a plane of a frame on another turn.
    ///
    /// # Cost
    /// O(entities + points) to find or make the copy.
    pub fn object_on_turn(&mut self, name: &Name, turn: i32) -> Result<Name, SketchError> {
        match self.object(name)? {
            SketchObject::Point(point) => {
                let id = self.point_on_turn(point, turn)?;
                Ok(self.point(id).name.clone())
            }
            SketchObject::Entity(entity) => {
                let id = self.entity_on_turn(entity, turn)?;
                Ok(self.entity(id).name.clone())
            }
            SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => {
                Err(SketchError::WrongEntityKind(name.clone()))
            }
        }
    }

    /// The original of the copy of a point or an entity named `name`, with the turn of the copy counted from it; none
    /// for an object that is no copy or a name of no point or entity.
    ///
    /// # Cost
    /// One lookup in the index.
    pub fn original_of(&self, name: &Name) -> Option<(Name, i32)> {
        match self.object(name).ok()? {
            SketchObject::Point(point) => {
                let copy = self.point(point).copy?;
                Some((self.point(copy.of).name.clone(), copy.turn))
            }
            SketchObject::Entity(entity) => {
                let copy = self.entity(entity).copy?;
                Some((self.entity(copy.of).name.clone(), copy.turn))
            }
            SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => None,
        }
    }

    /// Brings the copies up to date after a batch of edits or an update of the derivations (module doc): where the
    /// sketch goes around, every copy entity takes the copies of the points of its original (or its moved curve)
    /// again, its constraints checked against its kind; every copy that nothing uses goes. Copies in a sketch that no
    /// longer goes around are left for the solve, which refuses them as lost.
    ///
    /// # Returns
    /// True if a copy went, which changes the structure of the sketch.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] if the original of a copy entity changed its kind and a constraint on the
    /// copy needs the old one, or became a text.
    ///
    /// # Cost
    /// O(copies · (entities + constraints + points)).
    pub(crate) fn settle_copies(&mut self) -> Result<bool, SketchError> {
        let entities_before = self.entities().count();
        let points_before = self.points().count();
        // What nothing uses goes first, so that no copy is brought up to date in vain.
        let unused: Vec<EntityId> = self
            .entities()
            .filter(|(id, e)| e.copy.is_some() && self.constraints_on_entity(*id).is_empty())
            .map(|(id, _)| id)
            .collect();
        for id in unused {
            self.delete_entity(id);
        }
        if self.turn_motion().is_some() {
            let copies: Vec<EntityId> = self
                .entities()
                .filter(|(_, e)| e.copy.is_some())
                .map(|(id, _)| id)
                .collect();
            for id in copies {
                self.recopy(id)?;
            }
        }
        let unused: Vec<SketchPointId> = self
            .points()
            .filter(|(id, p)| p.copy.is_some() && !self.is_point_used(*id))
            .map(|(id, _)| id)
            .collect();
        for id in unused {
            self.remove_point(id);
        }
        Ok(self.entities().count() != entities_before || self.points().count() != points_before)
    }

    /// Brings the copy entity `id` up to date with its original: the kind of the original on the copies of its points,
    /// made where they do not exist yet, the constraints on the copy checked against its kind, and its old points that
    /// nothing uses any more gone.
    ///
    /// # Errors
    /// [`SketchError::NoOtherTurn`] if the sketch does not go around; [`SketchError::WrongEntityKind`] if the original
    /// changed its kind and a constraint on the copy needs the old one, or became a text.
    ///
    /// # Preconditions
    /// `id` is a copy.
    pub(crate) fn recopy(&mut self, id: EntityId) -> Result<(), SketchError> {
        let copy = self
            .entity(id)
            .copy
            .expect("only a copy is brought up to date with its original");
        let geometry = self.copied_geometry(copy)?;
        let old = self.entity(id).geometry.points();
        self.set_geometry(id, geometry);
        for c in self.constraints_on_entity(id) {
            self.check_constraint(&self.constraint(c).constraint)?;
        }
        self.remove_unused(&old);
        Ok(())
    }

    /// The copies of the point on other turns, ascending by ID.
    ///
    /// # Cost
    /// O(points).
    pub(crate) fn copies_of_point(&self, of: SketchPointId) -> Vec<SketchPointId> {
        self.points()
            .filter(|(_, p)| p.copy.is_some_and(|c| c.of == of))
            .map(|(id, _)| id)
            .collect()
    }

    /// The copies of the entity on other turns, ascending by ID.
    ///
    /// # Cost
    /// O(entities).
    pub(crate) fn copies_of_entity(&self, of: EntityId) -> Vec<EntityId> {
        self.entities()
            .filter(|(_, e)| e.copy.is_some_and(|c| c.of == of))
            .map(|(id, _)| id)
            .collect()
    }

    /// True if an entity, a constraint, a copy on another turn or a pattern about it uses the point: it cannot go
    /// without them.
    ///
    /// # Cost
    /// O(entities + constraints + points + patterns).
    pub(crate) fn is_point_used(&self, p: SketchPointId) -> bool {
        !self.entities_on_point(p).is_empty()
            || !self.constraints_on_point(p).is_empty()
            || !self.copies_of_point(p).is_empty()
            || self.is_center_of_pattern(p)
    }

    /// True if a constraint, a copy on another turn, a pattern that repeats it or follows it or an offset of it uses
    /// the entity: it cannot go without them.
    ///
    /// # Cost
    /// O(entities + constraints + patterns).
    pub(crate) fn is_entity_used(&self, e: EntityId) -> bool {
        !self.constraints_on_entity(e).is_empty()
            || !self.copies_of_entity(e).is_empty()
            || self.is_seed(e)
            || self.is_guide_of_pattern(e)
            || self.is_offset(e)
    }

    /// Marks the points and entities of a content that are copies on another turn, all of which are in the sketch
    /// already. An original can have been made after its copy: an entity that takes the place of another takes over its
    /// copies.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] for an original the content lacks or has as an
    /// object of another class; [`SketchError::WrongEntityKind`] with a copy that is none: on turn 0, of a copy, or an
    /// entity whose kind and points are not those of its original on the turn; [`SketchError::NoOtherTurn`] in a sketch
    /// whose Faces do not go around.
    ///
    /// # Cost
    /// O(copies · points), to find the copies of the points of an original.
    pub(crate) fn restore_copies(
        &mut self,
        points: Vec<(SketchPointId, TurnCopy<Name>)>,
        entities: Vec<(EntityId, TurnCopy<Name>)>,
    ) -> Result<(), SketchError> {
        let copied: BTreeSet<SketchPointId> = points.iter().map(|&(id, _)| id).collect();
        for (id, copy) in points {
            let of = self.point_id(&copy.of)?;
            let name = &self.point(id).name;
            if copy.turn == 0 || copied.contains(&of) {
                return Err(SketchError::WrongEntityKind(name.clone()));
            }
            self.motion_of_turn(copy.turn, name)?;
            self.set_point_copy(id, TurnCopy { of, turn: copy.turn });
        }
        let copied: BTreeSet<EntityId> = entities.iter().map(|&(id, _)| id).collect();
        for (id, copy) in entities {
            let of = self.entity_id(&copy.of)?;
            if copy.turn == 0 || copied.contains(&of) {
                return Err(SketchError::WrongEntityKind(self.entity(id).name.clone()));
            }
            // The copy has the kind and the points of its original on the turn; its numbers (a radius, a moved curve)
            // are those of the original.
            let copy = TurnCopy { of, turn: copy.turn };
            let geometry = self.copied_geometry(copy)?;
            let stored = &self.entity(id).geometry;
            if geometry.token() != stored.token() || geometry.points() != stored.points() {
                return Err(SketchError::WrongEntityKind(self.entity(id).name.clone()));
            }
            self.set_geometry(id, geometry);
            self.set_entity_copy(id, copy);
        }
        Ok(())
    }

    /// Counts the turns of the copies the other way: a copy k turns on becomes one −k turns on, for an R that is the
    /// inverse of the one before. Every copy stays where it is.
    ///
    /// # Cost
    /// O(points + entities).
    pub(crate) fn count_turns_the_other_way(&mut self) {
        let points: Vec<_> = self.points().filter_map(|(id, p)| Some((id, p.copy?))).collect();
        for (id, copy) in points {
            self.set_point_copy(
                id,
                TurnCopy {
                    turn: -copy.turn,
                    ..copy
                },
            );
        }
        let entities: Vec<_> = self.entities().filter_map(|(id, e)| Some((id, e.copy?))).collect();
        for (id, copy) in entities {
            self.set_entity_copy(
                id,
                TurnCopy {
                    turn: -copy.turn,
                    ..copy
                },
            );
        }
    }

    /// Rᵗᵘʳⁿ, the motion of the turn `turn` of the sketch.
    ///
    /// # Errors
    /// [`SketchError::NoOtherTurn`] with `name` if the sketch does not go around.
    pub(crate) fn motion_of_turn(&self, turn: i32, name: &Name) -> Result<Motion2, SketchError> {
        self.turn_motion()
            .map(|r| r.power(turn))
            .ok_or_else(|| SketchError::NoOtherTurn(name.clone()))
    }

    /// Nothing, unless the sketch has copies on other turns and does not go around any more: no system can be built of
    /// it, since nothing says where the copies lie.
    ///
    /// # Errors
    /// [`SketchError::Lost`] with the copies.
    ///
    /// # Cost
    /// One look at the turns of the Faces; without them O(points + entities).
    pub(crate) fn refuse_lost_copies(&self) -> Result<(), SketchError> {
        if self.turn_motion().is_some() {
            return Ok(());
        }
        let points = self.points().filter(|(_, p)| p.copy.is_some());
        let entities = self.entities().filter(|(_, e)| e.copy.is_some());
        let mut copies: Vec<Name> = points
            .map(|(_, p)| p.name.clone())
            .chain(entities.map(|(_, e)| e.name.clone()))
            .collect();
        if copies.is_empty() {
            return Ok(());
        }
        copies.sort();
        Err(SketchError::Lost(copies))
    }

    /// The geometry of the copy `copy` of an entity: the kind of the original on the copies of its points on the turn,
    /// a circle with its radius, a fixed curve with its curve moved by Rᵗᵘʳⁿ and the Curve on the Faces it keeps, which
    /// is the image of the copy as of its original; made where they do not exist yet.
    ///
    /// # Errors
    /// [`SketchError::NoOtherTurn`] if the sketch does not go around; [`SketchError::WrongEntityKind`] for a text or a
    /// plane of a frame.
    pub(crate) fn copied_geometry(
        &mut self,
        copy: TurnCopy<EntityId>,
    ) -> Result<EntityGeometry<SketchPointId>, SketchError> {
        let original = self.entity(copy.of).clone();
        let motion = self.motion_of_turn(copy.turn, &original.name)?;
        let geometry = match &original.geometry {
            EntityGeometry::Text(_) | EntityGeometry::FixedPlane(_) => {
                return Err(SketchError::WrongEntityKind(original.name));
            }
            EntityGeometry::FixedCurve(f) => EntityGeometry::FixedCurve(f.moved(&motion.in_space())),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_) => original.geometry.clone(),
        };
        geometry.try_map(|p| self.point_on_turn(*p, copy.turn))
    }
}
